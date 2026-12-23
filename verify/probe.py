#!/usr/bin/env python3
"""Read-only USB probe for a stock SP-1."""
import glob
from pathlib import Path
import sys

USB_IDS = {(0x2367, 0x1701), (0x3302, 0x43CC)}


def scan_sysfs_usb():
    hits = []
    for name in sorted(glob.glob("/sys/bus/usb/devices/*")):
        dev = Path(name)
        try:
            vid = int((dev / "idVendor").read_text().strip(), 16)
            pid = int((dev / "idProduct").read_text().strip(), 16)
        except Exception:
            continue
        if (vid, pid) in USB_IDS:
            fields = (dev / key for key in ("manufacturer", "product", "serial"))
            values = (p.read_text().strip() if p.exists() else "" for p in fields)
            hits.append((dev.name, vid, pid, *values))
    return hits


def scan_serial_ports():
    pats = ["/dev/ttyACM*", "/dev/cu.usbmodem*", "/dev/tty.usbmodem*"]
    return [port for pat in pats for port in sorted(glob.glob(pat))]


def main():
    print("SP-1 Read-Only USB Probe (ZERO writes)")
    hits = scan_sysfs_usb()
    if hits:
        for bus, vid, pid, mfr, prod, ser in hits:
            print(f"  USB match [{bus}]: {vid:04X}:{pid:04X} mfr={mfr!r} prod={prod!r} serial={ser!r}")
    else:
        print("  No SP-1 (2367:1701) or Protocol Max (3302:43CC) found via sysfs.")

    ports = scan_serial_ports()
    if ports:
        print("  Serial ports:", ", ".join(ports))
    else:
        print("  No CDC-ACM serial ports detected.")

    if "--banner" in sys.argv and ports:
        try:
            import serial
        except ImportError:
            print("  pyserial not installed; skipping read-only banner check.")
            return 0
        for port in ports:
            try:
                with serial.Serial(port, 115200, timeout=0.5) as s:
                    data = s.read(256)
                    if data:
                        print(f"  [{port}] passive banner: {data!r}")
            except Exception as e:
                print(f"  [{port}] open skipped: {e}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
