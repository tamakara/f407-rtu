#!/usr/bin/env python3
"""
Step 6: RS485 Modbus RTU 自动化验证与压测脚本 (仅依赖 pyserial)
用法: python modbus_rtu_test.py COMx [--slave 1] [--baud 115200] [--stress 200]
"""

import argparse
import struct
import sys
import time
import serial


def crc16_modbus(data: bytes) -> int:
    crc = 0xFFFF
    for b in data:
        crc ^= b
        for _ in range(8):
            if crc & 1:
                crc = (crc >> 1) ^ 0xA001
            else:
                crc >>= 1
    return crc


def build_frame(slave: int, pdu: bytes) -> bytes:
    body = bytes([slave]) + pdu
    crc = crc16_modbus(body)
    return body + struct.pack("<H", crc)


def transact(ser: serial.Serial, frame: bytes, expect_len: int = 0, timeout_s: float = 0.25) -> bytes:
    ser.reset_input_buffer()
    ser.write(frame)
    ser.flush()

    deadline = time.perf_counter() + timeout_s
    buf = bytearray()
    last_rx = 0.0
    while time.perf_counter() < deadline:
        n = ser.in_waiting
        if n > 0:
            buf.extend(ser.read(n))
            last_rx = time.perf_counter()
            if expect_len > 0 and len(buf) >= expect_len:
                break
        else:
            if len(buf) > 0 and (time.perf_counter() - last_rx) >= 0.006:
                break
            time.sleep(0.0005)
    return bytes(buf)


def verify_crc(resp: bytes) -> bool:
    if len(resp) < 4:
        return False
    rx_crc = struct.unpack("<H", resp[-2:])[0]
    return rx_crc == crc16_modbus(resp[:-2])


def run_tests(port: str, baud: int, slave: int, stress_n: int) -> int:
    print(f"=== Opening {port} @ {baud} 8N1 (Slave={slave}) ===")
    ser = serial.Serial(port, baudrate=baud, bytesize=8, parity="N", stopbits=1, timeout=0.05)
    time.sleep(0.05)
    fails = 0

    try:
        # 1. FC 0x04: Read 18 Input Registers (0..17)
        req = build_frame(slave, struct.pack(">BHH", 0x04, 0, 18))
        rsp = transact(ser, req, expect_len=1 + 1 + 1 + 36 + 2)
        if not verify_crc(rsp) or len(rsp) != 41 or rsp[1] != 0x04 or rsp[2] != 36:
            print(f"[FAIL] FC04 Read Input Regs: rsp={rsp.hex(' ')}")
            fails += 1
        else:
            regs = struct.unpack(">18H", rsp[3:-2])
            ch_mv = [struct.unpack(">h", struct.pack(">H", r))[0] for r in regs[0:4]]
            fsm_names = {0: "INIT", 1: "RUN", 2: "FAULT", 3: "RECOVER"}
            slot = "B" if (regs[14] & 0x0100) else "A"
            print(
                f"[PASS] FC04 Read 18 Input Regs: ch_mv={ch_mv} | "
                f"FSM={fsm_names.get(regs[12], regs[12])} mask=0x{regs[13]:02X} "
                f"slot={slot} uptime={regs[15]}s seq={regs[16]} max_jitter={regs[17]}us"
            )

        # 2. FC 0x03: Read 8 Holding Registers (0..7)
        req = build_frame(slave, struct.pack(">BHH", 0x03, 0, 8))
        rsp = transact(ser, req, expect_len=1 + 1 + 1 + 16 + 2)
        if not verify_crc(rsp) or len(rsp) != 21 or rsp[1] != 0x03:
            print(f"[FAIL] FC03 Read Holding Regs: rsp={rsp.hex(' ')}")
            fails += 1
        else:
            hregs = struct.unpack(">8H", rsp[3:-2])
            print(f"[PASS] FC03 Read 8 Holding Regs: {list(hregs)}")

        # 3. FC 0x06: Write Single Holding Reg (HR[1]=MB_HR_CTRL_CMD: 1=inject transient -> 3=clear)
        req = build_frame(slave, struct.pack(">BHH", 0x06, 1, 1))
        rsp = transact(ser, req, expect_len=8)
        if not verify_crc(rsp) or rsp != req:
            print(f"[FAIL] FC06 Write CTRL=1: rsp={rsp.hex(' ')}")
            fails += 1
        else:
            time.sleep(0.05)
            chk = transact(ser, build_frame(slave, struct.pack(">BHH", 0x04, 12, 2)), expect_len=9)
            fsm_st, fmask = struct.unpack(">HH", chk[3:-2]) if verify_crc(chk) and len(chk) == 9 else (-1, -1)
            # Clear fault (HR[1] = 3)
            clr_req = build_frame(slave, struct.pack(">BHH", 0x06, 1, 3))
            clr_rsp = transact(ser, clr_req, expect_len=8)
            if fsm_st == 2 and fmask == 8 and clr_rsp == clr_req:
                print(f"[PASS] FC06 Remote FSM Control: HR[1]=1 -> FAULT(mask=0x{fmask:02X}) -> HR[1]=3 cleared")
            else:
                print(f"[FAIL] FC06 FSM verify: fsm={fsm_st}, mask={fmask}")
                fails += 1

        # 4. FC 0x10: Write Multiple Holding Regs (HR[3..4]=SCRATCH_0..1 = [0x1234, 0x5678]) + readback
        req = build_frame(slave, struct.pack(">BHHBHH", 0x10, 3, 2, 4, 0x1234, 0x5678))
        rsp = transact(ser, req, expect_len=8)
        rb = transact(ser, build_frame(slave, struct.pack(">BHH", 0x03, 3, 2)), expect_len=9)
        if verify_crc(rsp) and len(rsp) == 8 and rsp[1] == 0x10 and verify_crc(rb) and struct.unpack(">HH", rb[3:-2]) == (0x1234, 0x5678):
            print("[PASS] FC10 Write Multiple Regs (HR[3..4]=0x1234, 0x5678) + Readback OK")
        else:
            print(f"[FAIL] FC10 Write Multiple Regs: rsp={rsp.hex(' ')} rb={rb.hex(' ')}")
            fails += 1

        # 5. Exception Codes: 0x01 (Illegal Function), 0x02 (Illegal Addr), 0x03 (Illegal Qty)
        ex_cases = [
            ("EX 0x01 Illegal FC", struct.pack(">BHH", 0x05, 0, 0), 0x85, 0x01),
            ("EX 0x02 Illegal Addr", struct.pack(">BHH", 0x04, 0x0050, 1), 0x84, 0x02),
            ("EX 0x03 Illegal Qty", struct.pack(">BHH", 0x04, 0, 0), 0x84, 0x03),
        ]
        for name, pdu, exp_fc, exp_code in ex_cases:
            rsp = transact(ser, build_frame(slave, pdu), expect_len=5)
            if verify_crc(rsp) and len(rsp) == 5 and rsp[1] == exp_fc and rsp[2] == exp_code:
                print(f"[PASS] {name}: rsp={rsp.hex(' ')}")
            else:
                print(f"[FAIL] {name}: rsp={rsp.hex(' ')}")
                fails += 1

        # 6. Bad CRC Injection: must be silently ignored (no response)
        bad_frame = bytearray(build_frame(slave, struct.pack(">BHH", 0x04, 0, 4)))
        bad_frame[-1] ^= 0xFF
        rsp = transact(ser, bytes(bad_frame), expect_len=0, timeout_s=0.12)
        if len(rsp) == 0:
            print("[PASS] Bad CRC silently ignored (0 bytes reply, check 'rs485' crc_err++)")
        else:
            print(f"[FAIL] Bad CRC got unexpected reply: {rsp.hex(' ')}")
            fails += 1

        # 7. Continuous RTU Stress Test
        if stress_n > 0:
            req = build_frame(slave, struct.pack(">BHH", 0x04, 0, 18))
            err = 0
            rtts_ms = []
            t_all0 = time.perf_counter()
            for _ in range(stress_n):
                t0 = time.perf_counter()
                rsp = transact(ser, req, expect_len=41, timeout_s=0.2)
                dt_ms = (time.perf_counter() - t0) * 1000.0
                if verify_crc(rsp) and len(rsp) == 41 and rsp[1] == 0x04:
                    rtts_ms.append(dt_ms)
                else:
                    err += 1
            total_s = time.perf_counter() - t_all0
            avg_ms = sum(rtts_ms) / len(rtts_ms) if rtts_ms else 0.0
            max_ms = max(rtts_ms) if rtts_ms else 0.0
            rate = stress_n / total_s if total_s > 0 else 0.0
            status = "PASS" if err == 0 else "FAIL"
            if err > 0:
                fails += 1
            print(
                f"[{status}] Stress {stress_n}/{stress_n}: {total_s:.2f}s ({rate:.1f} req/s), "
                f"avg RTT={avg_ms:.2f}ms, max RTT={max_ms:.2f}ms, err={err}"
            )
    finally:
        ser.close()

    print(f"=== Done: {'ALL PASSED' if fails == 0 else f'{fails} FAILED'} ===")
    return 0 if fails == 0 else 1


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="f407-rtu RS485 Modbus RTU verifier")
    parser.add_argument("port", help="USB-RS485 COM port, e.g. COM9")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--slave", type=int, default=1)
    parser.add_argument("--stress", type=int, default=200)
    args = parser.parse_args()
    sys.exit(run_tests(args.port, args.baud, args.slave, args.stress))
