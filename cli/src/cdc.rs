use crate::Result;
use serialport::{ClearBuffer, SerialPort, SerialPortType};
use std::collections::BTreeMap;
use std::io::{BufRead, BufReader, Read, Write};
use std::str::FromStr;
use std::time::Duration;

pub struct Port(Box<dyn SerialPort>);

fn discover() -> Result<String> {
    let names: Vec<_> = serialport::available_ports()?.into_iter().filter_map(|p| {
        let SerialPortType::UsbPort(usb) = p.port_type else { return None };
        matches!((usb.vid, usb.pid), (0x3302, 0x43cc) | (0x1209, 0x5350)).then_some(p.port_name)
    }).collect();
    // prefer the callout node where macos lists both names
    let paths: Vec<_> = names.iter().map(String::as_str).filter(|path| {
        !path.strip_prefix("/dev/tty.").is_some_and(|id| {
            names.iter().any(|p| p.strip_prefix("/dev/cu.") == Some(id))
        })
    }).collect();
    match paths.as_slice() {
        [] => Err("no SP-1 CDC port found, specify --port".into()),
        [path] => Ok((*path).to_owned()),
        _ => Err(format!("choose a CDC port with --port: {}", paths.join(", ")).into()),
    }
}

fn validate(cmd: &str) -> Result<()> {
    let valid = match cmd.split(' ').collect::<Vec<_>>().as_slice() {
        ["status" | "perf" | "selftest" | "pincheck" | "peq" | "dfu"]
        | ["bypass", "on" | "off"]
        | ["slot", "0" | "1" | "2" | "3"]
        | ["out", "auto" | "hp" | "spk" | "bt"]
        | ["usb", "mode"]
        | ["usb", "mode", "2.0" | "5.1" | "5.1.2" | "7.1"]
        | ["dyson", "status"]
        | ["loudness", "off" | "apple" | "full" | "status"]
        | ["atmos", "off" | "near" | "mid" | "far" | "status" | "selftest"]
        | ["atmos", "target", "dolby" | "apple"]
        | ["atmos", "dist", "front" | "side" | "aux" | "fc", "off" | "near" | "mid" | "far"]
        | ["atmos", "layout", "51" | "71" | "512"]
        | ["spatial", "off" | "crossfeed" | "apple" | "dolby" | "status"] => true,
        ["vol", db] => db.parse::<f32>().is_ok_and(f32::is_finite),
        ["loudness", "ref", spl] => spl.parse::<f32>().is_ok_and(|v| (65.0..=95.0).contains(&v)),
        _ => false,
    };
    if !valid || cmd.len() >= 96 {
        return Err(format!("invalid CDC command: {cmd:?}").into());
    }
    Ok(())
}

fn response(cmd: &str, input: impl Read) -> Result<String> {
    let mut remaining = match cmd {
        "pincheck" | "atmos status" => 2,
        "peq" => 11,
        "perf" => 7, // budget plus asrc, atmos, spatial, loudness, peq and total
        _ => 1,
    };
    let mut reader = BufReader::new(input.take(4096));
    let mut reply = String::new();
    while remaining > 0 {
        let start = reply.len();
        reader.read_line(&mut reply).map_err(|e| format!("CDC {cmd}: {e}"))?;
        let line = &reply[start..];
        if !line.ends_with('\n') || line.trim().is_empty() {
            return Err(format!("incomplete CDC {cmd} reply").into());
        }
        // skip unsolicited async dyson bridge notifications
        if ["DYSON CMD ", "DYSON EQ LOCKED", "DYSON FAN "].into_iter().any(|s| line.starts_with(s)) {
            reply.truncate(start);
        } else if line.starts_with("ERR") {
            return Err(format!("CDC {cmd}: {}", line.trim()).into());
        } else {
            remaining -= 1;
        }
    }
    reply.truncate(reply.trim_end().len());
    Ok(reply)
}

impl Port {
    pub fn open(path: Option<&str>) -> Result<Self> {
        let path = path.map_or_else(discover, |s| Ok(s.to_owned()))?;
        // pincheck walks eight leds at 200 ms each before the adc line
        let mut serial = serialport::new(path, 115_200).timeout(Duration::from_secs(4)).open()?;
        serial.write_data_terminal_ready(true)?;
        serial.clear(ClearBuffer::Input)?;
        Ok(Self(serial))
    }

    pub fn command(&mut self, cmd: &str) -> Result<String> {
        validate(cmd)?;
        let _ = self.0.clear(ClearBuffer::Input);
        self.0.write_all(format!("{cmd}\n").as_bytes())?;
        self.0.flush()?;
        response(cmd, &mut self.0)
    }

    pub fn echo(&mut self, cmd: &str) -> Result<String> {
        let reply = self.command(cmd)?;
        println!("{reply}");
        Ok(reply)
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

    fn flag(&self, key: &str, [off, on]: [&str; 2]) -> Result<bool> {
        let v = self.get(key)?;
        if v != off && v != on {
            return Err(format!("invalid {key}={v}").into());
        }
        Ok(v == on)
    }

    fn codecs(&self, states: [&str; 2]) -> Result<Codecs> {
        Ok(Codecs { cs42: self.flag("cs42", states)?, tas: self.flag("tas", states)? })
    }
}

const BIT: [&str; 2] = ["0", "1"];

pub struct Codecs {
    pub cs42: bool,
    pub tas: bool,
}

pub struct Status {
    pub resetreas: u32,
    pub codecs: Codecs,
    pub usb_stream: bool,
    pub pkts: u32,
    pub fill: u32,
    pub underruns: u64,
    pub overruns: u64,
    pub slot: u8,
    pub bypass: bool,
    pub vol_db: f32,
}

impl FromStr for Status {
    type Err = Box<dyn std::error::Error>;

    fn from_str(s: &str) -> Result<Self> {
        let f = Fields::parse(s, "sp1-dac")?;
        f.get("fw")?;
        let resetreas = u32::from_str_radix(f.get("resetreas")?.trim_start_matches("0x"), 16)?;
        let codecs = f.codecs(BIT)?;
        let usb_stream = f.flag("usb_stream", BIT)?;
        let pkts = f.get("pkts")?.parse()?;
        let fill = f.get("fill")?.parse()?;
        let underruns = f.get("urun")?.parse()?;
        let overruns = f.get("orun")?.parse()?;
        let slot = f.get("slot")?.parse()?;
        let bypass = f.flag("bypass", BIT)?;
        f.get("out")?.parse::<u8>()?;
        f.get("spatial")?;
        f.get("loudness")?;
        let vol_db = f.get("vol")?.strip_suffix("dB").ok_or("missing dB suffix")?.parse()?;
        f.get("bt")?;
        Ok(Self { resetreas, codecs, usb_stream, pkts, fill, underruns, overruns, slot, bypass, vol_db })
    }
}

pub struct Power {
    pub vbus: bool,
    pub charging: bool,
    pub pgood: bool,
    pub iset: i32,
}

pub struct Selftest {
    pub codecs: Codecs,
    pub power: Power,
    pub i2s_restarts: u64,
    pub icode: bool,
}

impl FromStr for Selftest {
    type Err = Box<dyn std::error::Error>;

    fn from_str(s: &str) -> Result<Self> {
        let f = Fields::parse(s, "SELFTEST")?;
        let codecs = f.codecs(["OFFLINE", "OK"])?;
        let power = Power {
            vbus: f.flag("vbus", BIT)?,
            charging: f.flag("chg", BIT)?,
            pgood: f.flag("pgood", BIT)?,
            iset: f.get("iset")?.parse()?,
        };
        let i2s_restarts = f.get("i2s_rst")?.parse()?;
        let icode = f.flag("icode", BIT)?;
        f.flag("fn", BIT)?;
        Ok(Self { codecs, power, i2s_restarts, icode })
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
    f.flag("P0.27", BIT)?;
    f.get("P1.00")?.parse::<i32>()?;
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    const STATUS: &str = "sp1-dac fw=1.0 resetreas=0x0000000a cs42=1 tas=1 usb_stream=1 pkts=12000 fill=48 urun=2 orun=3 slot=2 bypass=0 out=1 spatial=crossfeed loudness=apple vol=-12.50dB bt=OFF\r\n";
    const SELFTEST: &str = "SELFTEST cs42=OK tas=OFFLINE i2s_rst=0 icode=1 vbus=1 chg=0 pgood=1 fn=0 iset=-1\r\n";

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
        assert_eq!((s.i2s_restarts, s.icode, s.power.iset), (0, true, -1));
        assert!(SELFTEST.replace("fn=0", "fn=2").parse::<Selftest>().is_err());
    }

    #[test]
    fn perf_telemetry() {
        validate("perf").unwrap();
        let mut lines = String::from("PERF blocks=42 budget=85333cyc@64MHz\r\n");
        for stage in ["asrc", "atmos", "spatial", "loudness", "peq", "total"] {
            assert!(response("perf", lines.as_bytes()).is_err());
            lines.push_str("  ");
            lines.push_str(stage);
            lines.push_str(" last=   600 ema=   512 peak=   700 (0.6%)\r\n");
        }
        assert_eq!(response("perf", lines.as_bytes()).unwrap(), lines.trim_end());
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
        for cmd in [
            "vol -3.5", "slot 3", "out bt", "usb mode", "usb mode 5.1", "usb mode 5.1.2",
            "dyson status", "atmos layout 512", "atmos target apple", "atmos dist side far",
            "loudness ref 65", "spatial apple", "spatial dolby",
        ] {
            validate(cmd).unwrap();
        }
        for cmd in [
            "slot 4", "status\ndfu", "vol NaN", "loudness ref 40", "loudness ref 121",
            "out speaker", "usb mode 9.1", "spatial studio", "atmos target sony",
            "atmos dist lfe far",
        ] {
            assert!(validate(cmd).is_err());
        }
    }
}
