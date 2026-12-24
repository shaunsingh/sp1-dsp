use crate::Result;
#[cfg(target_os = "macos")]
use crate::mask;

#[cfg(target_os = "macos")]
const UUIDS: [&str; 4] = [
    "2DD10010-1C37-452D-8979-D1B4A787D0A4",
    "2DD10020-1C37-452D-8979-D1B4A787D0A4",
    "2DD12000-1C37-452D-8979-D1B4A787D0A4",
    "2DD12007-1C37-452D-8979-D1B4A787D0A4",
];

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
            let entries = controller[group].as_array().into_iter().flatten();
            for devices in entries.filter_map(serde_json::Value::as_object) {
                matches.extend(devices.keys().filter(|s| zone(s)).map(|s| (s.as_str(), state)));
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
            println!("{}", mask(&format!("BLE advertisement: name={name:?} local={local:?} RSSI={rssi} dBm services={services:?}")));
            found = true;
        }
    }
    if !found { println!("BLE: no matching advertisements in 5 s"); }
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
                println!("Classic: {:?} {state}", mask(name));
            }
        }
        Err(err) => eprintln!("Classic state unknown: {}", mask(&err.to_string())),
    }
    if let Err(err) = advertisements() {
        eprintln!("BLE state unknown (python3 / bleak): {}", mask(&err.to_string()));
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

    const MTU: usize = 20;
    const MAX_PAYLOAD: usize = 256;

    fn fragment(kind: u8, payload: &[u8]) -> Result<Vec<Vec<u8>>> {
        if payload.len() > MAX_PAYLOAD { return Err("wp01 payload exceeds 256 bytes".into()); }
        let body = [&[kind][..], payload].concat();
        let parts = body.chunks(MTU - 1);
        let first = 0x80 | (parts.len() as u8 - 1);
        Ok(parts.enumerate().map(|(idx, part)| {
            let header = if idx == 0 { first } else { idx as u8 };
            [&[header][..], part].concat()
        }).collect())
    }

    #[derive(Default)]
    struct Reassembler {
        total: usize,
        next: usize,
        body: Vec<u8>,
    }

    impl Reassembler {
        fn push(&mut self, frame: &[u8]) -> Result<Option<(u8, Vec<u8>)>> {
            // keep partial data only after a valid non-final fragment
            let mut msg = std::mem::take(self);
            if !(2..=MTU).contains(&frame.len()) { return Err("invalid wp01 fragment size".into()); }
            let index = usize::from(frame[0] & 0x7f);
            if frame[0] & 0x80 != 0 {
                if index > MAX_PAYLOAD / (MTU - 1) { return Err("too many wp01 fragments".into()); }
                msg = Self { total: index + 1, ..Self::default() };
            } else if msg.total == 0 || index != msg.next {
                return Err("stray or out-of-order wp01 fragment".into());
            }
            msg.next += 1;
            msg.body.extend_from_slice(&frame[1..]);
            if msg.body.len() > MAX_PAYLOAD + 1 { return Err("wp01 payload exceeds 256 bytes".into()); }
            if msg.next == msg.total { return Ok(Some((msg.body[0], msg.body[1..].to_vec()))); }
            if frame.len() != MTU { return Err("short non-final wp01 fragment".into()); }
            *self = msg;
            Ok(None)
        }
    }

    #[test]
    fn attribute_packets() {
        let get = |id: u16| fragment(0x90, &id.to_le_bytes());
        let set = |id: u16, value: &[u8]| {
            let len = (value.len() as u16).to_le_bytes();
            fragment(0x93, &[&id.to_le_bytes()[..], &len, value].concat())
        };
        let subscribe = |id: u16| fragment(0x96, &[&id.to_le_bytes()[..], &[0]].concat());
        assert_eq!(get(0x400a).unwrap(), [[0x80, 0x90, 0x0a, 0x40]]);
        assert_eq!(set(0x400b, &[5, 6]).unwrap(), [[0x80, 0x93, 0x0b, 0x40, 2, 0, 5, 6]]);
        assert_eq!(subscribe(0x401a).unwrap(), [[0x80, 0x96, 0x1a, 0x40, 0]]);
        assert!(set(0x4010, &[0; 253]).is_err());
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
