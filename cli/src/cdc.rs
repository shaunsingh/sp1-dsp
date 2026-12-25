use crate::{Result, hcd, mask};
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
        [] => Err("no SP1 CDC port found, specify --port".into()),
        [path] => Ok((*path).to_owned()),
        _ => Err(format!("choose a CDC port with --port: {}", paths.join(", ")).into()),
    }
}

fn decimal(s: &str) -> Option<u32> {
    if !s.bytes().all(|b| b.is_ascii_digit()) { return None; }
    s.parse().ok()
}

fn plain_db(s: &str) -> bool {
    let s = s.strip_prefix(['-', '+']).unwrap_or(s);
    let mut dot = false;
    let mut digits = false;
    let mut value: u32 = 0;
    let mut scale: u32 = 1;
    for b in s.bytes() {
        if !dot && b == b'.' {
            dot = true;
            continue;
        }
        if !b.is_ascii_digit() { return false; }
        digits = true;
        if scale == 1_000_000 { continue; }
        if value > 99_999_999 { return false; }
        value = value * 10 + u32::from(b - b'0');
        if dot { scale *= 10; }
    }
    digits
}

// secrets must not reach an error text
fn shown(cmd: &str) -> &str {
    ["dyson ltk", "dyson account"].into_iter()
        .find(|name| cmd.strip_prefix(name).is_some_and(|rest| !matches!(rest, " clear" | " status")))
        .unwrap_or(cmd)
}

// 16 bytes as hex digits, dashes as in a guid are skipped
pub(crate) fn secret(text: &str) -> Result<String> {
    let digits: String = text.trim().chars().filter(|c| *c != '-').collect();
    if digits.len() != 32 || !digits.bytes().all(|b| b.is_ascii_hexdigit()) {
        return Err("expected 32 hex digits".into());
    }
    Ok(digits)
}

pub(crate) fn dyson_eq_lock(on: bool) -> &'static str {
    if on { "dyson eq-lock on" } else { "dyson eq-lock off" }
}

pub(crate) fn validate(cmd: &str) -> Result<()> {
    let hex = |s: &str| s.bytes().all(|b| b.is_ascii_hexdigit());
    let spl = |s: &str| plain_db(s) && s.parse::<f64>().is_ok_and(|v| (65.0..=120.0).contains(&v));
    let valid = match cmd.split(' ').collect::<Vec<_>>().as_slice() {
        ["status" | "perf" | "selftest" | "pincheck" | "peq" | "dfu"]
        | ["bypass", "on" | "off"]
        | ["slot", "0" | "1" | "2" | "3"]
        | ["out", "auto" | "hp" | "spk" | "bt"]
        | ["usb", "mode"]
        | ["usb", "mode", "2.0" | "5.1" | "5.1.2" | "7.1"]
        | ["dyson", "status" | "connect" | "disconnect"]
        | ["dyson", "eq-lock", "on" | "off"]
        | ["dyson", "ltk" | "account", "clear" | "status"]
        | ["bt", "status" | "caps" | "codec"]
        | ["bt", "codec", "auto" | "js51" | "xq"]
        | ["bt", "input", "auto" | "usb" | "bt"]
        | ["bt", "source" | "sink", "pair" | "connect" | "off"]
        | ["bt", "load-hcd", "commit" | "abort" | "erase"]
        | ["loudness", "off" | "apple" | "full" | "status"]
        | ["loudness", "adaptive", "on" | "off"]
        | ["atmos", "off" | "near" | "mid" | "far" | "status" | "selftest"]
        | ["atmos", "target", "dolby" | "apple"]
        | ["atmos", "dist", "front" | "side" | "aux" | "fc", "off" | "near" | "mid" | "far"]
        | ["atmos", "layout", "51" | "71" | "512"]
        | ["atmos", "slot", "1" | "2" | "3" | "4"]
        | ["visualizer", "on" | "off" | "status"]
        | ["spatial", "off" | "crossfeed" | "apple" | "dolby" | "status"] => true,
        ["vol", db] => plain_db(db) && db.parse::<f32>().is_ok_and(f32::is_finite),
        ["loudness", "ref", level]
        | ["route", "hp" | "spk" | "bt", "0" | "1" | "2" | "3", "on" | "off", level] => spl(level),
        ["dyson", "ltk" | "account", digits] => digits.len() == 32 && hex(digits),
        ["bt", "load-hcd", "begin", len, crc, sha, ver] => {
            decimal(len).is_some_and(|n| (1..=hcd::MAX_LEN).contains(&(n as usize)))
                && crc.len() == 8 && hex(crc) && sha.len() == 64 && hex(sha)
                && decimal(ver).is_some_and(|v| v <= 255)
        }
        ["bt", "load-hcd", "chunk", off, data] => {
            (2..=2 * hcd::CHUNK).contains(&data.len()) && data.len().is_multiple_of(2) && hex(data)
                && decimal(off).is_some_and(|n| n as usize <= hcd::MAX_LEN - data.len() / 2)
        }
        _ => false,
    };
    let limit = if cmd.starts_with("bt load-hcd ") { 544 } else { 96 };
    if !valid || cmd.len() >= limit {
        return Err(format!("invalid CDC command: {:?}", shown(cmd)).into());
    }
    Ok(())
}

fn response(cmd: &str, input: impl Read) -> Result<String> {
    let cmd = if cmd.starts_with("bt load-hcd chunk ") { "bt load-hcd chunk" } else { shown(cmd) };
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
        // worst-case 32-page erase plus partial-erase slices can exceed 4 s
        let mut serial = serialport::new(path, 115_200).timeout(Duration::from_secs(8)).open()?;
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
        println!("{}", mask(&reply));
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
    pub out: u8,
    pub route: Option<u8>,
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
        let out = f.get("out")?.parse::<u8>()?;
        let route = f.0.get("route").map(|v| v.parse::<u8>()).transpose()?;
        f.get("spatial")?;
        f.get("loudness")?;
        let vol_db = f.get("vol")?.strip_suffix("dB").ok_or("missing dB suffix")?.parse()?;
        f.get("bt")?;
        Ok(Self { resetreas, codecs, usb_stream, pkts, fill, underruns, overruns, slot, bypass, out, route, vol_db })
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
        let extended = format!("{} input=bt codec=sbc rate=48000 buffer=5 ppm=-2 losses=1 crc=0 hcd=valid\r\n", STATUS.trim());
        let reply = response("status", extended.as_bytes()).unwrap();
        reply.parse::<Status>().unwrap();
        assert_eq!(mask(&reply), extended.trim());
        assert_eq!((s.resetreas, s.pkts, s.fill), (10, 12000, 48));
        assert_eq!((s.underruns, s.overruns, s.slot, s.route), (2, 3, 2, None));
        let with_route: Status = STATUS.replace("out=1 ", "out=1 route=2 ").parse().unwrap();
        assert_eq!(with_route.route, Some(2));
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
            "dyson status", "dyson connect", "dyson disconnect", "atmos layout 512", "atmos target apple", "atmos dist side far",
            "atmos slot 1", "atmos slot 4", "visualizer on", "visualizer off", "visualizer status",
            "loudness ref 65", "loudness ref 82.5", "loudness ref 120", "spatial apple", "spatial dolby",
            "loudness adaptive on", "loudness adaptive off", "bt status", "bt caps",
            "bt source pair", "bt source connect", "bt source off", "bt sink pair", "bt sink connect",
            "bt sink off", "bt load-hcd commit", "bt load-hcd abort", "bt load-hcd erase",
        ] {
            validate(cmd).unwrap();
        }
        for cmd in [
            "slot 4", "status\ndfu", "vol NaN", "loudness ref 40", "loudness ref 121",
            "out speaker", "usb mode 9.1", "spatial studio", "atmos target sony",
            "atmos dist lfe far", "atmos slot 0", "atmos slot 5", "visualizer", "visualizer yes", "bt source", "bt source on", "bt sink scan", "bt caps extra",
            "bt status\nbt off", "bt load-hcd erase now", "bt load-hcd", "loudness adaptive yes",
            "dyson eq-lock", "dyson eq-lock yes", "dyson eq-lock on off",
            "loudness ref 64.99", "loudness ref 120.01", "loudness ref 1e2", "loudness ref NaN",
        ] {
            assert!(validate(cmd).is_err());
        }
    }

    #[test]
    fn dyson_eq_lock_reply() {
        for (on, said) in [(true, "DYSON EQ-LOCK ON"), (false, "DYSON EQ-LOCK OFF")] {
            let cmd = dyson_eq_lock(on);
            validate(cmd).unwrap();
            // the lock may turn the headset back before it answers
            let reply = format!("DYSON CMD eq=0\r\nDYSON EQ LOCKED (peq active)\r\n{said}\r\n");
            assert_eq!(response(cmd, reply.as_bytes()).unwrap(), said);
        }
        assert!(response(dyson_eq_lock(true), b"ERR dyson status|connect\r\n".as_slice()).is_err());
    }

    #[test]
    fn dyson_secrets() {
        let guid = "00112233-4455-6677-8899-AABBccddeeff";
        let digits = secret(guid).unwrap();
        assert_eq!(digits, "00112233445566778899AABBccddeeff");
        for bad in ["", "0011", &digits[1..], &format!("{digits}0"), &digits.replace('f', "g"), &format!("{digits}\n00")] {
            let err = secret(bad).unwrap_err().to_string();
            assert_eq!(err, "expected 32 hex digits");
        }
        for name in ["ltk", "account"] {
            for arg in [&digits, "clear", "status"] { validate(&format!("dyson {name} {arg}")).unwrap(); }
            for bad in [guid, &digits[2..], "", "wipe"] {
                let err = validate(&format!("dyson {name} {bad}")).unwrap_err().to_string();
                assert_eq!(err, format!("invalid CDC command: \"dyson {name}\""));
            }
            // no failure repeats the secret, whatever the firmware says
            let cmd = format!("dyson {name} {digits}");
            for reply in ["ERR dyson not saved\r\n", "", "OK"] {
                let err = response(&cmd, reply.as_bytes()).unwrap_err().to_string();
                assert!(!err.contains(&digits[..8]) && err.contains(name), "{err}");
            }
            let ok = format!("DYSON EQ LOCKED\r\nOK dyson {name} saved\r\n");
            assert_eq!(response(&cmd, ok.as_bytes()).unwrap(), format!("OK dyson {name} saved"));
        }
    }

    #[test]
    fn validate_upload() {
        let sha = "Ac".repeat(32);
        let begin = format!("bt load-hcd begin 126976 1a2B3c4D {sha} 2");
        validate(&begin).unwrap();
        validate(&format!("bt load-hcd chunk 0 {}", "ff".repeat(256))).unwrap();
        validate("bt load-hcd chunk 126975 0A").unwrap();
        for bad in [
            begin.replace("126976", "0"), begin.replace("126976", "126977"),
            begin.replace("1a2B3c4D", "1234567"), begin.replace("1a2B3c4D", "1234567g"),
            begin.replace(&sha, &sha[1..]), begin.replace('A', "x"), begin.replace(" 2", " -1"),
            format!("{begin}\nstatus"), format!("bt load-hcd chunk 0 {}", "ff".repeat(257)),
        ] {
            assert!(validate(&bad).is_err(), "{bad}");
        }
        for args in ["0 ", "0 a", "0 0z", "0 aa bb", "-1 aa", "0 aa\r", "126975 aabb", "4294967296 aa"] {
            assert!(validate(&format!("bt load-hcd chunk {args}")).is_err());
        }
    }
}
