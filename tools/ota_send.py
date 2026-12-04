#!/usr/bin/env python3
"""
f407-rtu Serial A/B OTA Sender (Stage 8A)

Usage examples:
  python tools/ota_send.py --port COM5 --slot b --file app/build/Debug-SlotB/app.bin
  python tools/ota_send.py --port COM5 --slot b --file app/build/Debug-SlotB-Bad/app.bin
  python tools/ota_send.py --port COM5 --slot b --file app/build/Debug-SlotB/app.bin --delay-ms 25
"""

import argparse
import os
import struct
import sys
import time
import zlib

try:
    import serial
except ImportError:
    print("ERROR: pyserial not installed. Run: pip install pyserial")
    sys.exit(1)

SOF = b"\xAA\x55"
CHUNK_SIZE = 256


def read_until_token(ser: serial.Serial, tokens, timeout_s: float) -> str:
    buf = ""
    deadline = time.time() + timeout_s
    while time.time() < deadline:
        chunk = ser.read(ser.in_waiting or 1)
        if chunk:
            text = chunk.decode("ascii", errors="replace")
            sys.stdout.write(text)
            sys.stdout.flush()
            buf += text
            for tok in tokens:
                if tok in buf:
                    return tok
    return ""


def ensure_rescue_shell(ser: serial.Serial) -> bool:
    ser.reset_input_buffer()
    # Probe current prompt (could be bl>, rtu>, or idle)
    ser.write(b"\r\n")
    tok = read_until_token(ser, ["bl> ", "rtu> "], timeout_s=1.2)
    if tok == "bl> ":
        return True
    if tok == "rtu> ":
        print("\n[HOST] Detected App CLI (rtu>), sending 'ota rescue'...")
        ser.write(b"ota rescue\r\n")
        tok = read_until_token(ser, ["bl> "], timeout_s=4.0)
        return tok == "bl> "

    print("\n[HOST] No prompt detected yet. Please press RESET on board (or hold KEY0)...")
    # Repeatedly send 'b' during wait window to catch Bootloader 300ms window
    deadline = time.time() + 10.0
    buf = ""
    while time.time() < deadline:
        ser.write(b"b")
        chunk = ser.read(ser.in_waiting or 1)
        if chunk:
            text = chunk.decode("ascii", errors="replace")
            sys.stdout.write(text)
            sys.stdout.flush()
            buf += text
            if "bl> " in buf:
                return True
        time.sleep(0.05)
    return False


def main() -> int:
    parser = argparse.ArgumentParser(description="f407-rtu Framed Serial OTA Sender")
    parser.add_argument("--port", required=True, help="Serial port, e.g. COM5")
    parser.add_argument("--baud", type=int, default=115200, help="Baud rate (default: 115200)")
    parser.add_argument("--slot", required=True, choices=["a", "b", "A", "B"], help="Target slot: a or b")
    parser.add_argument("--file", required=True, help="Path to firmware .bin file")
    parser.add_argument("--delay-ms", type=int, default=0,
                        help="Optional delay per 256B packet (useful for mid-transfer power-pull testing)")
    args = parser.parse_args()

    if not os.path.isfile(args.file):
        print(f"ERROR: File not found: {args.file}")
        return 1

    with open(args.file, "rb") as f:
        fw = f.read()

    total_size = len(fw)
    fw_crc32 = zlib.crc32(fw) & 0xFFFFFFFF
    slot = args.slot.lower()
    total_pkts = (total_size + CHUNK_SIZE - 1) // CHUNK_SIZE

    print(f"[HOST] File : {args.file}")
    print(f"[HOST] Slot : {slot.upper()} | Size : {total_size} B ({total_pkts} pkts) | CRC32 : 0x{fw_crc32:08X}")

    with serial.Serial(args.port, args.baud, timeout=0.5) as ser:
        if not ensure_rescue_shell(ser):
            print("\n[HOST] ERROR: Failed to enter Bootloader Rescue Shell (bl>).")
            return 1

        cmd = f"ota {slot} {total_size} 0x{fw_crc32:08X}\r\n"
        print(f"\n[HOST] Sending: {cmd.strip()}")
        ser.write(cmd.encode("ascii"))

        tok = read_until_token(ser, ["READY\r\n", "ERR_"], timeout_s=12.0)
        if tok != "READY\r\n":
            print("\n[HOST] ERROR: Target did not respond READY.")
            return 1

        t0 = time.time()
        offset = 0
        seq = 0
        retries_total = 0

        while offset < total_size:
            payload = fw[offset:offset + CHUNK_SIZE]
            header = struct.pack("<HH", seq & 0xFFFF, len(payload))
            pkt_crc = zlib.crc32(header + payload) & 0xFFFFFFFF
            frame = SOF + header + payload + struct.pack("<I", pkt_crc)

            sent_ok = False
            for attempt in range(8):
                ser.write(frame)
                ser.flush()
                ack = ser.read(1)
                if ack == b"K":
                    sent_ok = True
                    break
                elif ack == b"E":
                    print("\n[HOST] ERROR: Target reported Flash write error ('E').")
                    return 1
                else:
                    retries_total += 1
                    time.sleep(0.05)

            if not sent_ok:
                print(f"\n[HOST] ERROR: Packet seq={seq} failed after retries (power pulled or link lost).")
                return 1

            offset += len(payload)
            seq += 1

            pct = int(offset * 100 / total_size)
            bar_len = 28
            filled = int(bar_len * offset / total_size)
            bar = "#" * filled + "-" * (bar_len - filled)
            sys.stdout.write(f"\r[HOST] [{bar}] {pct:3d}% ({offset}/{total_size} B, retries={retries_total})")
            sys.stdout.flush()

            if args.delay_ms > 0:
                time.sleep(args.delay_ms / 1000.0)

        elapsed = time.time() - t0
        speed_kbps = (total_size / 1024.0) / max(elapsed, 0.001)
        print(f"\n[HOST] Transfer done in {elapsed:.2f}s ({speed_kbps:.1f} KB/s). Waiting target verify & reboot...\n")

        tok = read_until_token(ser, ["DONE_REBOOT", "ERR_"], timeout_s=8.0)
        if tok != "DONE_REBOOT":
            print("\n[HOST] ERROR: Target verification/commit failed.")
            return 1

        # Also show first 4 seconds of boot log after reboot!
        print("\n[HOST] Watching post-OTA boot log (4s)...")
        read_until_token(ser, ["[OTA] Self-test PASSED", "ROLLBACK"], timeout_s=4.5)
        print("\n[HOST] Done.")
        return 0


if __name__ == "__main__":
    sys.exit(main())
