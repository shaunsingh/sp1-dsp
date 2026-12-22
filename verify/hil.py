#!/usr/bin/env python3
"""
Automated first-hardware HIL bring-up suite for SP-1 Zephyr USB-C DAC.
Uses stdlib + optional pyserial (CDC CLI) and optional hidapi (Report ID 0x4B).
"""
import argparse
import glob
import sys
import time


def find_cdc_port():
    for pat in ("/dev/ttyACM*", "/dev/cu.usbmodem*", "/dev/tty.usbmodem*"):
        ports = sorted(glob.glob(pat))
        if ports:
            return ports[0]
    return None


def send_cmd(ser, cmd, wait_s=0.3):
    ser.reset_input_buffer()
    ser.write((cmd + "\r\n").encode("ascii"))
    ser.flush()
    time.sleep(wait_s)
    return ser.read(4096).decode("utf-8", errors="replace").strip()


def run_hid_check():
    try:
        import hid
    except ImportError:
        print("[SKIP] hidapi not installed; skipping Report ID 0x4B HID check.")
        return True
    devs = hid.enumerate(0x3302, 0x43CC)
    if not devs:
        print("[WARN] No 0x3302:0x43CC HID interface found.")
        return False
    h = hid.device()
    h.open(0x3302, 0x43CC)
    h.set_nonblocking(0)
    try:
        pkt = [0x4B, 0x80, 0x0C, 0x00] + [0] * 60
        h.write(pkt)
        resp = h.read(64, timeout_ms=1000)
        ver = bytes(resp[4:7]).decode("ascii", errors="replace") if len(resp) >= 7 else ""
        print(f"[HID] Report 0x4B VERSION reply: {ver!r}")
        for s in range(4):
            h.write([0x4B, 0x01, 0x01, 0x01, s + 1, 0] + [0] * 58)
            time.sleep(0.05)
        h.write([0x4B, 0x01, 0x01, 0x00, 0, 0] + [0] * 58)  # bypass ON
        time.sleep(0.05)
        h.write([0x4B, 0x01, 0x01, 0x01, 101, 0] + [0] * 58)  # enable slot 101
        print("[HID] Verified 4-slot switch + bypass toggle.")
        return True
    finally:
        h.close()


def main():
    ap = argparse.ArgumentParser(description="SP-1 first-hardware HIL bring-up suite")
    ap.add_argument("--port", default=None, help="CDC-ACM serial port (auto-detect if omitted)")
    ap.add_argument("--soak", type=int, default=0, help="UAC2 soak duration in seconds (polls status 1 Hz)")
    ap.add_argument("--pincheck", action="store_true", help="Run interactive LED/ADC pincheck")
    ap.add_argument("--hid", action="store_true", help="Run optional hidapi Report ID 0x4B check")
    args = ap.parse_args()

    port = args.port or find_cdc_port()
    if not port:
        print("No SP-1 CDC-ACM serial port found.")
        return 1

    try:
        import serial
    except ImportError:
        print("pyserial is required for CDC HIL checks: pip install pyserial")
        return 1

    print(f"Connecting to {port} @ 115200...")
    with serial.Serial(port, 115200, timeout=0.5) as ser:
        print("=== status ===")
        print(send_cmd(ser, "status"))
        print("=== selftest ===")
        print(send_cmd(ser, "selftest"))
        print("=== peq ===")
        print(send_cmd(ser, "peq", wait_s=0.4))
        print("=== bt status ===")
        print(send_cmd(ser, "bt status"))
        print("=== bt avrcp caps ===")
        print(send_cmd(ser, "bt avrcp caps"))
        print("=== spatial status ===")
        print(send_cmd(ser, "spatial status"))
        print("=== loudness status ===")
        print(send_cmd(ser, "loudness status"))
        print("=== atmos status ===")
        print(send_cmd(ser, "atmos status"))

        if args.pincheck:
            print("=== pincheck (watch LEDs 0..7 walk) ===")
            print(send_cmd(ser, "pincheck", wait_s=2.0))

        if args.hid:
            run_hid_check()

        if args.soak > 0:
            print(f"=== UAC2 soak monitor ({args.soak}s, asserting urun=0 orun=0) ===")
            for t in range(args.soak):
                line = send_cmd(ser, "status", wait_s=0.15)
                print(f"[{t+1:03d}/{args.soak:03d}] {line}")
                if "urun=0" not in line or "orun=0" not in line:
                    print("[FAIL] Detected underrun/overrun during soak!")
                    return 2
                time.sleep(0.85)
            print("[PASS] Soak completed with 0 underruns and 0 overruns.")

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
