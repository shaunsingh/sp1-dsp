use crate::Result;
use serialport::SerialPortType;

const TARGETS: [(u16, u16, &str); 2] = [
    (0x2367, 0x1701, "stock SP-1"),
    (0x3302, 0x43cc, "WalkPlay SP-1"),
];

#[cfg(target_os = "macos")]
pub(crate) fn profiler(kind: &str) -> Result<serde_json::Value> {
    let output = std::process::Command::new("/usr/sbin/system_profiler")
        .args(["-json", kind])
        .output()?;
    if !output.status.success() {
        return Err(format!("{kind}: {}", String::from_utf8_lossy(&output.stderr)).into());
    }
    let mut data: serde_json::Value = serde_json::from_slice(&output.stdout)?;
    if !data[kind].is_array() {
        return Err(format!("missing {kind} in profiler output").into());
    }
    Ok(data[kind].take())
}

#[cfg(any(target_os = "macos", test))]
fn usb_id(field: &serde_json::Value) -> Option<u16> {
    if let Some(n) = field.as_u64() {
        return u16::try_from(n).ok();
    }
    let id = field.as_str()?.split_whitespace().next()?;
    u16::from_str_radix(id.trim_start_matches("0x"), 16).ok()
}

#[cfg(any(target_os = "macos", test))]
fn descriptors<'a>(data: &'a serde_json::Value, found: &mut Vec<&'a serde_json::Value>) {
    if let Some(items) = data.as_array() {
        for item in items {
            let vid = usb_id(&item["USBDeviceKeyVendorID"]).or_else(|| usb_id(&item["vendor_id"]));
            let pid = usb_id(&item["USBDeviceKeyProductID"]).or_else(|| usb_id(&item["product_id"]));
            if TARGETS.iter().any(|&(v, p, _)| (vid, pid) == (Some(v), Some(p))) {
                found.push(item);
            }
            descriptors(&item["_items"], found);
        }
    }
}

pub fn probe() -> Result<()> {
    #[cfg(target_os = "macos")]
    {
        let tree = profiler("SPUSBHostDataType")
            .ok()
            .filter(|v| v.as_array().is_some_and(|a| !a.is_empty()))
            .map_or_else(|| profiler("SPUSBDataType"), Ok);
        match tree {
            Ok(data) => {
                let mut found = vec![];
                descriptors(&data, &mut found);
                println!("USB descriptors: {} matches", found.len());
                for descriptor in found {
                    println!("{}", serde_json::to_string_pretty(descriptor)?);
                }
            }
            Err(err) => eprintln!("USB descriptors unavailable: {err}"),
        }
    }

    let hid = hidapi::HidApi::new();
    let ports = serialport::available_ports();
    if let Err(err) = &hid {
        eprintln!("HID enumeration unavailable: {err}");
    }
    if let Err(err) = &ports {
        eprintln!("serial enumeration unavailable: {err}");
    }
    for (vid, pid, label) in TARGETS {
        println!("{label} ({vid:04X}:{pid:04X})");
        if let Ok(api) = &hid {
            let mut count = 0;
            for d in api.device_list().filter(|d| d.vendor_id() == vid && d.product_id() == pid) {
                println!(
                    "  HID {} interface={} usage={:04X}:{:04X} manufacturer={} product={} serial={}",
                    d.path().to_string_lossy(), d.interface_number(), d.usage_page(), d.usage(),
                    d.manufacturer_string().unwrap_or("?"), d.product_string().unwrap_or("?"),
                    d.serial_number().unwrap_or("?")
                );
                count += 1;
            }
            if count == 0 {
                println!("  HID: none listed");
            }
        }
        if let Ok(list) = &ports {
            let mut count = 0;
            for port in list {
                if let SerialPortType::UsbPort(info) = &port.port_type
                    && (info.vid, info.pid) == (vid, pid)
                {
                    println!("  serial {} {info:?}", port.port_name);
                    count += 1;
                }
            }
            if count == 0 {
                println!("  serial: none listed");
            }
        }
    }
    hid?;
    ports?;
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn nested_usb_hub() {
        let data = serde_json::json!([{"_items": [
            {"vendor_id":"0x3302 (Vendor)", "product_id":"0x43CC"},
            {"vendor_id":"0x2367", "product_id":"0x43CC"},
            {"vendor_id":"0x2367", "product_id":"0x1701"}
        ]}]);
        let mut found = vec![];
        descriptors(&data, &mut found);
        assert_eq!(found.len(), 2);
        assert_eq!(found[1]["product_id"], "0x1701");
    }

    #[test]
    fn host_usb_tree() {
        let data = serde_json::json!([{"_items": [
            {"_name": "stem player", "USBDeviceKeyVendorID": "0x2367", "USBDeviceKeyProductID": "0x1701"},
            {"_name": "other", "USBDeviceKeyVendorID": "0x0b05", "USBDeviceKeyProductID": "0x1a8a"}
        ]}]);
        let mut found = vec![];
        descriptors(&data, &mut found);
        assert_eq!(found.len(), 1);
        assert_eq!(found[0]["_name"], "stem player");
    }
}
