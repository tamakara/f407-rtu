#!/usr/bin/env python3
"""
f407-rtu Modbus TCP Functional & Stress Test Suite (Zero External Dependencies)

Usage:
  python tools/modbus_tcp_test.py --host 192.168.10.2 --port 502 --stress 1000
"""

import argparse
import socket
import struct
import sys
import time

FSM_NAMES = {0: "INIT", 1: "RUN", 2: "FAULT", 3: "RECOVER"}


class ModbusTCPClient:
    def __init__(self, host: str, port: int = 502, timeout: float = 2.0):
        self.host = host
        self.port = port
        self.timeout = timeout
        self.sock = None
        self.tid = 0

    def connect(self):
        self.sock = socket.create_connection((self.host, self.port), timeout=self.timeout)
        self.sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)

    def close(self):
        if self.sock:
            self.sock.close()
            self.sock = None

    def _recv_exact(self, n: int) -> bytes:
        buf = bytearray()
        while len(buf) < n:
            chunk = self.sock.recv(n - len(buf))
            if not chunk:
                raise ConnectionError("Peer closed connection")
            buf.extend(chunk)
        return bytes(buf)

    def transact(self, pdu: bytes, unit_id: int = 1) -> bytes:
        self.tid = (self.tid + 1) & 0xFFFF
        mbap = struct.pack(">HHHB", self.tid, 0, len(pdu) + 1, unit_id)
        self.sock.sendall(mbap + pdu)

        rsp_mbap = self._recv_exact(7)
        rsp_tid, rsp_proto, rsp_len, rsp_uid = struct.unpack(">HHHB", rsp_mbap)
        assert rsp_tid == self.tid, f"TID mismatch: {rsp_tid} != {self.tid}"
        assert rsp_proto == 0, f"Proto mismatch: {rsp_proto}"
        assert rsp_uid == unit_id, f"UnitID mismatch: {rsp_uid}"
        return self._recv_exact(rsp_len - 1)

    def read_input_regs(self, start: int, qty: int):
        pdu = struct.pack(">BHH", 0x04, start, qty)
        rsp = self.transact(pdu)
        if rsp[0] & 0x80:
            return None, rsp[1]
        assert rsp[0] == 0x04 and rsp[1] == qty * 2
        return list(struct.unpack(f">{qty}H", rsp[2:])), 0

    def read_holding_regs(self, start: int, qty: int):
        pdu = struct.pack(">BHH", 0x03, start, qty)
        rsp = self.transact(pdu)
        if rsp[0] & 0x80:
            return None, rsp[1]
        assert rsp[0] == 0x03 and rsp[1] == qty * 2
        return list(struct.unpack(f">{qty}H", rsp[2:])), 0

    def write_single_reg(self, addr: int, val: int):
        pdu = struct.pack(">BHH", 0x06, addr, val & 0xFFFF)
        rsp = self.transact(pdu)
        if rsp[0] & 0x80:
            return False, rsp[1]
        assert rsp == pdu
        return True, 0

    def write_multi_regs(self, start: int, vals):
        qty = len(vals)
        pdu = struct.pack(f">BHHB{qty}H", 0x10, start, qty, qty * 2, *vals)
        rsp = self.transact(pdu)
        if rsp[0] & 0x80:
            return False, rsp[1]
        assert rsp == struct.pack(">BHH", 0x10, start, qty)
        return True, 0


def to_s16(v: int) -> int:
    return v - 65536 if v >= 32768 else v


def main() -> int:
    ap = argparse.ArgumentParser(description="f407-rtu Modbus TCP test & stress suite")
    ap.add_argument("--host", default="192.168.10.2")
    ap.add_argument("--port", type=int, default=502)
    ap.add_argument("--stress", type=int, default=1000, help="Number of stress requests")
    args = ap.parse_args()

    cli = ModbusTCPClient(args.host, args.port)
    print(f"[TEST] Connecting to Modbus TCP {args.host}:{args.port} ...")
    cli.connect()

    try:
        # 1. FC 0x04 Read Input Registers (0..17)
        ir, ex = cli.read_input_regs(0, 18)
        assert ex == 0 and ir is not None
        mv = [to_s16(ir[i]) for i in range(4)]
        slot_ch = "B" if (ir[14] & (1 << 8)) else "A"
        print(f"[PASS] FC 0x04 Read 18 Input Regs:")
        print(f"       Voltage(mV): CH0={mv[0]}  CH1={mv[1]}  CH2={mv[2]}  CH3={mv[3]}")
        print(f"       Raw / Flt  : CH0={ir[4]}/{ir[8]}  CH1={ir[5]}/{ir[9]}  CH2={ir[6]}/{ir[10]}  CH3={ir[7]}/{ir[11]}")
        print(f"       FSM={FSM_NAMES.get(ir[12], ir[12])}  FaultMask=0x{ir[13]:04X}  Slot={slot_ch}  "
              f"Uptime={ir[15]}s  Seq={ir[16]}  MaxJitter={ir[17]}us")

        # 2. FC 0x03 Read Holding Registers (0..7)
        hr, ex = cli.read_holding_regs(0, 8)
        assert ex == 0 and hr is not None
        orig_alpha = hr[0]
        print(f"[PASS] FC 0x03 Read 8 Holding Regs: alpha_x1000={hr[0]}, ctrl={hr[1]}, thresh={hr[2]} mV, scratch={hr[3:]}")

        # 3. FC 0x06 Write Single Register (alpha -> 200 -> restore)
        ok, ex = cli.write_single_reg(0, 200)
        assert ok and ex == 0
        hr2, ex = cli.read_holding_regs(0, 1)
        assert ex == 0 and hr2[0] == 200
        ok, ex = cli.write_single_reg(0, orig_alpha)
        assert ok and ex == 0
        print(f"[PASS] FC 0x06 Write Single Reg: alpha 80 -> 200 -> restored {orig_alpha}")

        # 4. FC 0x10 Write Multiple Registers (Scratch 3..6)
        pattern = [0x1234, 0x5678, 0xABCD, 0x0042]
        ok, ex = cli.write_multi_regs(3, pattern)
        assert ok and ex == 0
        rb, ex = cli.read_holding_regs(3, 4)
        assert ex == 0 and rb == pattern
        print(f"[PASS] FC 0x10 Write Multi Regs: wrote & verified {[hex(x) for x in rb]}")

        # 5. Standard Modbus Exception Codes (0x02 Illegal Addr, 0x03 Illegal Value)
        _, ex_addr = cli.read_input_regs(99, 1)
        assert ex_addr == 0x02, f"Expected ex 0x02, got {ex_addr}"
        _, ex_val = cli.write_single_reg(0, 5000)  # alpha_x1000 max is 1000
        assert ex_val == 0x03, f"Expected ex 0x03, got {ex_val}"
        print(f"[PASS] Exception Codes: Illegal Addr -> 0x02, Illegal Value (alpha=5000) -> 0x03")

        # 6. Remote Fault Control via FC 0x06 (inject transient -> verify FAULT -> clear -> verify RUN)
        ok, ex = cli.write_single_reg(1, 1)  # Inject transient fault
        assert ok and ex == 0
        time.sleep(0.15)
        ir_f, _ = cli.read_input_regs(12, 2)
        assert ir_f[0] == 2, f"Expected FSM=FAULT(2), got {ir_f[0]}"
        ok, ex = cli.write_single_reg(1, 3)  # Clear fault
        assert ok and ex == 0
        time.sleep(0.15)
        ir_r, _ = cli.read_input_regs(12, 2)
        assert ir_r[0] == 1, f"Expected FSM=RUN(1), got {ir_r[0]}"
        print(f"[PASS] Remote FSM Control: CTRL=1 -> FAULT(mask=0x{ir_f[1]:02X}) -> CTRL=3 -> RUN")

        # 7. High-Rate Stress Test (N continuous transactions)
        print(f"[TEST] Running {args.stress} continuous Modbus TCP transactions...")
        rtts_ms = []
        t_start = time.perf_counter()
        for i in range(args.stress):
            t0 = time.perf_counter()
            if (i % 5) == 0:
                ok, ex = cli.write_single_reg(7, i & 0xFFFF)
                assert ok and ex == 0
            else:
                regs, ex = cli.read_input_regs(0, 18)
                assert ex == 0 and len(regs) == 18
            rtts_ms.append((time.perf_counter() - t0) * 1000.0)
        total_s = time.perf_counter() - t_start
        avg_ms = sum(rtts_ms) / len(rtts_ms)
        max_ms = max(rtts_ms)
        print(f"[PASS] Stress {args.stress}/{args.stress} OK in {total_s:.2f}s "
              f"({args.stress / total_s:.1f} req/s, avg RTT={avg_ms:.2f} ms, max RTT={max_ms:.2f} ms)")

        # Re-read max jitter after stress test!
        ir_end, _ = cli.read_input_regs(16, 2)
        print(f"[INFO] Post-Stress Board Acq Seq={ir_end[0]}, Max 20ms Jitter={ir_end[1]} us")
        return 0
    finally:
        cli.close()


if __name__ == "__main__":
    sys.exit(main())
