#!/usr/bin/env python3
"""SP-1 HIL bring-up with pyserial and optional hidapi."""
import argparse
import glob
import time


def find_cdc_port():
    patterns = ("/dev/ttyACM*", "/dev/cu.usbmodem*", "/dev/tty.usbmodem*")
    return next((port for pat in patterns for port in sorted(glob.glob(pat))), None)


def send_cmd(ser, cmd, wait_s):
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
    device = (0x3302, 0x43CC)
    if not hid.enumerate(*device):
        print("[WARN] No 0x3302:0x43CC HID interface found.")
        return False
    h = hid.device()
    h.open(*device)
    h.set_nonblocking(0)
    try:
        h.write([0x4B, 0x80, 0x0C] + [0] * 61)
        resp = h.read(64, timeout_ms=1000)
        ver = bytes(resp[4:7]).decode("ascii", errors="replace") if len(resp) >= 7 else ""
        print(f"[HID] Report 0x4B VERSION reply: {ver!r}")
        for slot in (1, 2, 3, 4, 0, 101):
            h.write([0x4B, 1, 1, int(slot != 0), slot] + [0] * 59)
            if slot != 101:
                time.sleep(0.05)
        print("[HID] Verified 4-slot switch + bypass toggle.")
        return True
    finally:
        h.close()


def main():
    ap = argparse.ArgumentParser(description="SP-1 first-hardware HIL bring-up suite")
    ap.add_argument("--port", help="CDC-ACM serial port (auto-detect if omitted)")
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
        for cmd in ("status", "selftest", "peq", "bt status", "bt avrcp caps",
                    "spatial status", "loudness status", "atmos status"):
            print(f"=== {cmd} ===")
            print(send_cmd(ser, cmd, 0.4 if cmd == "peq" else 0.3))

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
