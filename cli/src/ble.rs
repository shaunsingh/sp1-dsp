use crate::Result;

pub const AUTH_SERVICE: &str = "2DD10010-1C37-452D-8979-D1B4A787D0A4";
pub const ATTR_SERVICE: &str = "2DD10020-1C37-452D-8979-D1B4A787D0A4";
pub const ZONE_SERVICE: &str = "2DD12000-1C37-452D-8979-D1B4A787D0A4";
pub const UUID_2007: &str = "2DD12007-1C37-452D-8979-D1B4A787D0A4";
pub const UUIDS: [&str; 4] = [AUTH_SERVICE, ATTR_SERVICE, ZONE_SERVICE, UUID_2007];
const MTU: usize = 20;
const MAX_PAYLOAD: usize = 256;
const MAX_CHUNKS: usize = (1 + MAX_PAYLOAD).div_ceil(MTU - 1);

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u16)]
pub enum Attribute {
    Anc = 0x400a,
    Eq = 0x400b,
    Battery = 0x401a,
    VolumeLimiter = 0x4010,
    AudioStatus = 0x4011,
    ConversationMode = 0x4012,
}

impl Attribute {
    pub fn get(self) -> Result<Vec<Vec<u8>>> {
        fragment(0x90, &(self as u16).to_le_bytes())
    }

    pub fn set(self, value: &[u8]) -> Result<Vec<Vec<u8>>> {
        if value.len() > MAX_PAYLOAD - 4 {
            return Err("attribute value exceeds 252 bytes".into());
        }
        let mut payload = (self as u16).to_le_bytes().to_vec();
        payload.extend((value.len() as u16).to_le_bytes());
        payload.extend(value);
        fragment(0x93, &payload)
    }

    pub fn subscribe(self) -> Result<Vec<Vec<u8>>> {
        let [lo, hi] = (self as u16).to_le_bytes();
        fragment(0x96, &[lo, hi, 0])
    }
}

pub fn fragment(kind: u8, payload: &[u8]) -> Result<Vec<Vec<u8>>> {
    if payload.len() > MAX_PAYLOAD {
        return Err("wp01 payload exceeds 256 bytes".into());
    }
    let mut body = vec![kind];
    body.extend(payload);
    let parts = body.chunks(MTU - 1);
    let first = 0x80 | (parts.len() as u8 - 1);
    Ok(parts.enumerate().map(|(idx, part)| {
        let mut frame = vec![if idx == 0 { first } else { idx as u8 & 0x7f }];
        frame.extend(part);
        frame
    }).collect())
}

#[derive(Default)]
pub struct Reassembler {
    total: usize,
    next: usize,
    kind: u8,
    payload: Vec<u8>,
}

impl Reassembler {
    pub fn push(&mut self, frame: &[u8]) -> Result<Option<(u8, Vec<u8>)>> {
        let result = self.consume(frame);
        if !matches!(result, Ok(None)) {
            *self = Self::default();
        }
        result
    }

    fn consume(&mut self, frame: &[u8]) -> Result<Option<(u8, Vec<u8>)>> {
        if !(2..=MTU).contains(&frame.len()) {
            return Err("invalid wp01 fragment size".into());
        }
        let index = usize::from(frame[0] & 0x7f);
        if frame[0] & 0x80 != 0 {
            if index >= MAX_CHUNKS {
                return Err("too many wp01 fragments".into());
            }
            self.total = index + 1;
            self.next = 1;
            self.kind = frame[1];
            self.payload.clear();
            self.payload.extend(&frame[2..]);
        } else {
            if self.total == 0 || index != self.next {
                return Err("stray or out-of-order wp01 fragment".into());
            }
            self.next += 1;
            self.payload.extend(&frame[1..]);
        }
        if self.payload.len() > MAX_PAYLOAD {
            return Err("wp01 payload exceeds 256 bytes".into());
        }
        if self.next == self.total {
            return Ok(Some((self.kind, std::mem::take(&mut self.payload))));
        }
        if frame.len() != MTU {
            return Err("short non-final wp01 fragment".into());
        }
        Ok(None)
    }
}

#[cfg(any(target_os = "macos", test))]
fn zone(name: &str) -> bool {
    let lower = name.to_ascii_lowercase();
    lower.contains("wp01") || (lower.contains("dyson") && lower.contains("zone"))
}

#[cfg(any(target_os = "macos", test))]
fn classic(data: &serde_json::Value) -> Vec<(&str, &'static str)> {
    let mut matches = vec![];
    for controller in data.as_array().into_iter().flatten() {
        for (group, state) in [
            ("device_connected", "connected"),
            ("device_not_connected", "not connected"),
        ] {
            for entry in controller[group].as_array().into_iter().flatten() {
                if let Some(devices) = entry.as_object() {
                    for name in devices.keys().filter(|name| zone(name)) {
                        matches.push((name.as_str(), state));
                    }
                }
            }
        }
    }
    matches
}

#[cfg(target_os = "macos")]
fn advertisements() -> Result<()> {
    const SCAN: &str = "
import asyncio, json
from bleak import BleakScanner
seen = asyncio.run(BleakScanner.discover(timeout=5.0, return_adv=True))
print(json.dumps([(d.name or '', a.local_name or '', a.service_uuids, a.rssi)
                  for d, a in seen.values()]))
";
    let output = std::process::Command::new("python3")
        .current_dir("/")
        .env_remove("PYTHONPATH")
        .args(["-B", "-c", SCAN])
        .output()?;
    if !output.status.success() {
        let error = String::from_utf8_lossy(&output.stderr);
        return Err(error.lines().last().unwrap_or("python3 scan failed").to_owned().into());
    }
    let devices: Vec<(String, String, Vec<String>, i32)> = serde_json::from_slice(&output.stdout)?;
    let mut found = false;
    for (name, local, services, rssi) in devices {
        if zone(&name) || zone(&local) || services.iter().any(|s| UUIDS.iter().any(|id| s.eq_ignore_ascii_case(id))) {
            println!("BLE advertisement: name={name:?} local={local:?} RSSI={rssi} dBm services={services:?}");
            found = true;
        }
    }
    if !found {
        println!("BLE: no matching advertisements in 5 s");
    }
    Ok(())
}

#[cfg(target_os = "macos")]
pub fn dyson_scan() -> Result<()> {
    let devices = crate::probe::profiler("SPBluetoothDataType");
    match &devices {
        Ok(data) => {
            let matches = classic(data);
            if matches.is_empty() {
                println!("Classic: no Dyson Zone / WP01 entry in system_profiler");
            }
            for (name, state) in matches {
                println!("Classic: {name:?} {state}");
            }
        }
        Err(err) => eprintln!("Classic state unknown: {err}"),
    }
    if let Err(err) = advertisements() {
        eprintln!("BLE state unknown (python3 / bleak): {err}");
        devices?;
    }
    Ok(())
}

#[cfg(not(target_os = "macos"))]
pub fn dyson_scan() -> Result<()> {
    Err("Dyson Zone scan requires macOS".into())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn classic_states() {
        let data = serde_json::json!([{
            "device_not_connected": [{"WP01": {}}],
            "device_connected": [{"Dyson Zone": {}}, {"Keyboard": {}}]
        }]);
        assert_eq!(classic(&data), [("Dyson Zone", "connected"), ("WP01", "not connected")]);
    }

    #[test]
    fn attribute_packets() {
        assert_eq!(Attribute::Anc.get().unwrap(), [[0x80, 0x90, 0x0a, 0x40]]);
        assert_eq!(Attribute::Eq.set(&[5, 6]).unwrap(), [[0x80, 0x93, 0x0b, 0x40, 2, 0, 5, 6]]);
        assert_eq!(Attribute::Battery.subscribe().unwrap(), [[0x80, 0x96, 0x1a, 0x40, 0]]);
        assert!(Attribute::VolumeLimiter.set(&[0; 253]).is_err());
    }

    #[test]
    fn every_payload_size() {
        for len in 0..=MAX_PAYLOAD {
            let payload: Vec<_> = (0..len).map(|i| i as u8).collect();
            let frames = fragment(0x91, &payload).unwrap();
            let mut rx = Reassembler::default();
            assert_eq!(frames[0][0], 0x80 | (frames.len() as u8 - 1));
            for (i, frame) in frames.iter().enumerate() {
                assert!(frame.len() <= MTU);
                if i > 0 {
                    assert_eq!(usize::from(frame[0]), i);
                }
                let message = rx.push(frame).unwrap();
                if i + 1 == frames.len() {
                    assert_eq!(message, Some((0x91, payload.clone())));
                } else {
                    assert_eq!(frame.len(), MTU);
                    assert!(message.is_none());
                }
            }
        }
        assert!(fragment(1, &[0; 257]).is_err());
    }

    #[test]
    fn stray_recovery() {
        let mut rx = Reassembler::default();
        let frames = fragment(1, &[8; 40]).unwrap();
        assert!(rx.push(&frames[1]).is_err());
        assert!(rx.push(&frames[0]).unwrap().is_none());
        assert!(rx.push(&frames[2]).is_err());
        assert!(rx.push(&frames[1]).is_err());
        assert!(rx.push(&frames[0]).unwrap().is_none());
        assert_eq!(rx.push(&[0x80, 2, 3]).unwrap(), Some((2, vec![3])));
    }
}
