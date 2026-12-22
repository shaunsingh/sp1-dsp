#!/usr/bin/env python3
"""
Non-destructive, strictly read-only USB probe for a stock Teenage Engineering SP-1.
Performs ZERO flash writes, ZERO eMMC writes, and ZERO bootloader mutations.
"""
import glob
import os
import sys

SP1_VID = 0x2367
SP1_PID = 0x1701
PROTO_MAX_VID = 0x3302
PROTO_MAX_PID = 0x43CC


def scan_sysfs_usb():
    hits = []
    for dev in sorted(glob.glob("/sys/bus/usb/devices/*")):
        vid_p = os.path.join(dev, "idVendor")
        pid_p = os.path.join(dev, "idProduct")
        if not (os.path.exists(vid_p) and os.path.exists(pid_p)):
            continue
        try:
            vid = int(open(vid_p).read().strip(), 16)
            pid = int(open(pid_p).read().strip(), 16)
        except Exception:
            continue
        if (vid, pid) in ((SP1_VID, SP1_PID), (PROTO_MAX_VID, PROTO_MAX_PID)):
            mfr = open(os.path.join(dev, "manufacturer")).read().strip() if os.path.exists(os.path.join(dev, "manufacturer")) else ""
            prod = open(os.path.join(dev, "product")).read().strip() if os.path.exists(os.path.join(dev, "product")) else ""
            ser = open(os.path.join(dev, "serial")).read().strip() if os.path.exists(os.path.join(dev, "serial")) else ""
            hits.append((os.path.basename(dev), vid, pid, mfr, prod, ser))
    return hits


def scan_serial_ports():
    pats = ["/dev/ttyACM*", "/dev/cu.usbmodem*", "/dev/tty.usbmodem*"]
    ports = []
    for p in pats:
        ports.extend(sorted(glob.glob(p)))
    return ports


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
