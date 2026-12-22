use crate::Result;
use serialport::{ClearBuffer, SerialPort, SerialPortType};
use std::collections::BTreeMap;
use std::io::{BufRead, BufReader, Read, Write};
use std::str::FromStr;
use std::time::Duration;

pub struct Port(Box<dyn SerialPort>);

fn discover() -> Result<String> {
    let mut paths = Vec::new();
    for port in serialport::available_ports()? {
        if let SerialPortType::UsbPort(usb) = port.port_type
            && matches!((usb.vid, usb.pid), (0x3302, 0x43cc) | (0x1209, 0x5350))
        {
            paths.push(port.port_name);
        }
    }
    // prefer the callout node where macos lists both names
    let names = paths.clone();
    paths.retain(|path| {
        !path.strip_prefix("/dev/tty.").is_some_and(|id| names.contains(&format!("/dev/cu.{id}")))
    });
    match paths.len() {
        0 => Err("no SP-1 CDC port found, specify --port".into()),
        1 => Ok(paths.remove(0)),
        _ => Err(format!("choose a CDC port with --port: {}", paths.join(", ")).into()),
    }
}

fn validate(cmd: &str) -> Result<()> {
    let valid = match cmd.split(' ').collect::<Vec<_>>().as_slice() {
        ["status" | "selftest" | "pincheck" | "peq" | "dfu"]
        | ["bypass", "on" | "off"]
        | ["slot", "0" | "1" | "2" | "3"]
        | ["out", "auto" | "hp" | "spk" | "bt"]
        | ["loudness", "off" | "apple" | "full" | "status"]
        | ["atmos", "off" | "near" | "mid" | "far" | "status" | "selftest"]
        | ["atmos", "layout", "51" | "71" | "512"]
        | ["spatial", "off" | "crossfeed" | "studio" | "spatial" | "status"] => true,
        ["vol", db] => db.parse::<f32>().is_ok_and(f32::is_finite),
        ["loudness", "ref", spl] => spl.parse::<f32>().is_ok_and(|v| (40.0..=120.0).contains(&v)),
        _ => false,
    };
    if !valid || cmd.len() >= 96 {
        return Err(format!("invalid CDC command: {cmd:?}").into());
    }
    Ok(())
}

fn response(cmd: &str, input: impl Read) -> Result<String> {
    let count = match cmd {
        "pincheck" => 2,
        "peq" => 11,
        _ => 1,
    };
    let mut reader = BufReader::new(input.take(4096));
    let mut reply = String::new();
    for _ in 0..count {
        let start = reply.len();
        reader.read_line(&mut reply).map_err(|e| format!("CDC {cmd}: {e}"))?;
        let line = &reply[start..];
        if !line.ends_with('\n') || line.trim().is_empty() {
            return Err(format!("incomplete CDC {cmd} reply").into());
        }
        if line.starts_with("ERR") {
            return Err(format!("CDC {cmd}: {}", line.trim()).into());
        }
    }
    reply.truncate(reply.trim_end().len());
    Ok(reply)
}

impl Port {
    pub fn open(path: Option<&str>) -> Result<Self> {
        let path = match path {
            Some(path) => path.to_owned(),
            None => discover()?,
        };
        // pincheck walks eight leds at 200 ms each before the adc line
        let mut serial = serialport::new(path, 115_200).timeout(Duration::from_secs(4)).open()?;
        serial.write_data_terminal_ready(true)?;
        serial.clear(ClearBuffer::Input)?;
        Ok(Self(serial))
    }

    pub fn command(&mut self, cmd: &str) -> Result<String> {
        validate(cmd)?;
        self.0.write_all(format!("{cmd}\n").as_bytes())?;
        self.0.flush()?;
        response(cmd, &mut self.0)
    }
}

struct Fields<'a>(BTreeMap<&'a str, &'a str>);

impl<'a> Fields<'a> {
    fn parse(line: &'a str, prefix: &str) -> Result<Self> {
        let mut words = line.split_ascii_whitespace();
        if words.next() != Some(prefix) {
            return Err(format!("expected {prefix} reply, got {line:?}").into());
        }
        let mut fields = BTreeMap::new();
        for word in words {
            let (key, val) = word.split_once('=').ok_or_else(|| format!("invalid field {word}"))?;
            if val.is_empty() || fields.insert(key, val).is_some() {
                return Err(format!("empty or duplicate field {key}").into());
            }
        }
        Ok(Self(fields))
    }

    fn get(&self, key: &str) -> Result<&str> {
        self.0.get(key).copied().ok_or_else(|| format!("missing CDC field {key}").into())
    }

    fn bit(&self, key: &str) -> Result<bool> {
        match self.get(key)? {
            "0" => Ok(false),
            "1" => Ok(true),
            v => Err(format!("invalid {key}={v}").into()),
        }
    }
}

#[derive(Debug)]
pub struct Codecs {
    pub cs42: bool,
    pub tas: bool,
}

#[derive(Debug)]
pub struct Status {
    pub fw: String,
    pub resetreas: u32,
    pub codecs: Codecs,
    pub usb_stream: bool,
    pub pkts: u32,
    pub fill: u32,
    pub underruns: u64,
    pub overruns: u64,
    pub slot: u8,
    pub bypass: bool,
    pub out: u8,
    pub spatial: String,
    pub loudness: String,
    pub vol_db: f32,
    pub bt: String,
}

impl FromStr for Status {
    type Err = Box<dyn std::error::Error>;

    fn from_str(s: &str) -> Result<Self> {
        let f = Fields::parse(s, "sp1-dac")?;
        Ok(Self {
            fw: f.get("fw")?.to_owned(),
            resetreas: u32::from_str_radix(f.get("resetreas")?.trim_start_matches("0x"), 16)?,
            codecs: Codecs { cs42: f.bit("cs42")?, tas: f.bit("tas")? },
            usb_stream: f.bit("usb_stream")?,
            pkts: f.get("pkts")?.parse()?,
            fill: f.get("fill")?.parse()?,
            underruns: f.get("urun")?.parse()?,
            overruns: f.get("orun")?.parse()?,
            slot: f.get("slot")?.parse()?,
            bypass: f.bit("bypass")?,
            out: f.get("out")?.parse()?,
            spatial: f.get("spatial")?.to_owned(),
            loudness: f.get("loudness")?.to_owned(),
            vol_db: f.get("vol")?.strip_suffix("dB").ok_or("missing dB suffix")?.parse()?,
            bt: f.get("bt")?.to_owned(),
        })
    }
}

#[derive(Debug)]
pub struct Power {
    pub vbus: bool,
    pub charging: bool,
    pub pgood: bool,
    pub iset: i32,
}

#[derive(Debug)]
pub struct Selftest {
    pub codecs: Codecs,
    pub power: Power,
    pub fn_pressed: bool,
}

impl FromStr for Selftest {
    type Err = Box<dyn std::error::Error>;

    fn from_str(s: &str) -> Result<Self> {
        let f = Fields::parse(s, "SELFTEST")?;
        let online = |key| -> Result<bool> {
            match f.get(key)? {
                "OK" => Ok(true),
                "OFFLINE" => Ok(false),
                v => Err(format!("invalid {key}={v}").into()),
            }
        };
        Ok(Self {
            codecs: Codecs { cs42: online("cs42")?, tas: online("tas")? },
            power: Power {
                vbus: f.bit("vbus")?,
                charging: f.bit("chg")?,
                pgood: f.bit("pgood")?,
                iset: f.get("iset")?.parse()?,
            },
            fn_pressed: f.bit("fn")?,
        })
    }
}

pub fn check_pincheck(reply: &str) -> Result<()> {
    let mut lines = reply.lines();
    if lines.next() != Some("PINCHECK walking LEDs 0..7...") {
        return Err("missing PINCHECK banner".into());
    }
    let f = Fields::parse(lines.next().ok_or("missing ADC line")?, "ADC")?;
    for key in ["L1", "L2", "F1", "F2", "F3", "F4", "VBATT"] {
        f.get(key)?.parse::<i16>()?;
    }
    f.bit("P0.27")?;
    f.get("P1.00")?.parse::<i32>()?;
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    const STATUS: &str = "sp1-dac fw=1.0 resetreas=0x0000000a cs42=1 tas=1 usb_stream=1 pkts=12000 fill=48 urun=2 orun=3 slot=2 bypass=0 out=1 spatial=crossfeed loudness=apple vol=-12.50dB bt=OFF\r\n";
    const SELFTEST: &str = "SELFTEST cs42=OK tas=OFFLINE vbus=1 chg=0 pgood=1 fn=0 iset=-1\r\n";

    #[test]
    fn firmware_status() {
        let s: Status = STATUS.parse().unwrap();
        assert_eq!((s.resetreas, s.pkts, s.fill), (10, 12000, 48));
        assert_eq!((s.underruns, s.overruns, s.slot), (2, 3, 2));
        assert!(s.usb_stream && !s.bypass);
        assert!((s.vol_db + 12.5).abs() < f32::EPSILON);
        assert!(STATUS.replace("urun=2 ", "").parse::<Status>().is_err());
        assert!(STATUS.replace("orun=3", "orun=bad").parse::<Status>().is_err());
    }

    #[test]
    fn firmware_selftest() {
        let s: Selftest = SELFTEST.parse().unwrap();
        assert!(s.codecs.cs42 && !s.codecs.tas);
        assert!(s.power.vbus && s.power.pgood && !s.power.charging);
        assert_eq!(s.power.iset, -1);
        assert!(SELFTEST.replace("fn=0", "fn=2").parse::<Selftest>().is_err());
    }

    #[test]
    fn line_framing() {
        let pins = "PINCHECK walking LEDs 0..7...\r\nADC L1=0 L2=-1 F1=1 F2=2 F3=3 F4=4 VBATT=3584 P0.27=0 P1.00=-1\r\n";
        let reply = response("pincheck", pins.as_bytes()).unwrap();
        check_pincheck(&reply).unwrap();
        assert!(response("pincheck", pins.trim_end().as_bytes()).is_err());
        assert!(response("slot 1", b"ERR slot must be 0..3\r\n".as_slice()).is_err());
    }

    #[test]
    fn validate_commands() {
        for cmd in ["vol -3.5", "slot 3", "out bt", "atmos layout 512", "loudness ref 40", "spatial studio"] {
            validate(cmd).unwrap();
        }
        for cmd in ["slot 4", "status\ndfu", "vol NaN", "loudness ref 121", "out speaker"] {
            assert!(validate(cmd).is_err());
        }
    }
}
