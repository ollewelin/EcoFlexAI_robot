#!/usr/bin/env python3
"""
EcoFlexAI T120F324 — Live Ethernet TCP FOC Motor Driver & MCP3208 ADC Tester

Connects to T120 (192.168.1.50:5000) via wired interface (192.168.1.129) and:
  - Queries live FOC motor status, DRV8304S SPI register readbacks, and 9x MCP3208
    current-sense channels (M1/M2/M3 SOA, SOB, SOC) via "MSTA".
  - Supports --enable ("MEN1": wakes U34/U38/U42 + auto-init, PWM remains OFF!),
    --disable ("MEN0": emergency stop / sleep mode), --clear ("MCLR"), and
    --poll N (read N samples).
"""

import argparse
import socket
import struct
import time


def recv_exact(sock: socket.socket, n: int) -> bytes:
    buf = bytearray()
    while len(buf) < n:
        chunk = sock.recv(n - len(buf))
        if not chunk:
            raise ConnectionError("TCP connection closed")
        buf.extend(chunk)
    return bytes(buf)


def query_msta(sock: socket.socket, cmd: bytes = b"MSTA"):
    sock.sendall(cmd)
    hdr = recv_exact(sock, 8)
    if hdr[:2] != b"EF" or hdr[2] != 0x02:
        raise ValueError(f"Unexpected header: {hdr.hex()}")
    status = hdr[3]
    seq, plen = struct.unpack("<HH", hdr[4:8])
    payload = recv_exact(sock, plen)
    f1, f2, f3, ocp1, ocp2, ocp3 = struct.unpack("<6H", payload[0:12])
    adc = struct.unpack("<9H", payload[12:30])
    adc_cnt, uptime_ms = struct.unpack("<II", payload[30:38])
    csa1, csa2, csa3, spi_last = struct.unpack("<4H", payload[38:46]) if len(payload) >= 46 else (0, 0, 0, 0)
    return {
        "seq": seq,
        "status": status,
        "mx_en_req": bool(status & 0x01),
        "drv_ready": bool(status & 0x02),
        "fault_latched": bool(status & 0x04),
        "nfault_raw": bool(status & 0x08),
        "pwm_global_en": bool(status & 0x10),
        "motor_en": (status >> 5) & 0x7,
        "fault1": (f1, f2, f3),
        "ocp": (ocp1, ocp2, ocp3),
        "csa": (csa1, csa2, csa3),
        "spi_last": spi_last,
        "m1_so": adc[0:3],
        "m2_so": adc[3:6],
        "m3_so": adc[6:9],
        "adc_cnt": adc_cnt,
        "uptime_ms": uptime_ms,
    }


def fmt_so(vals):
    # VREF = 2.500 V, 12-bit (4096 LSB)
    return "  ".join(f"{v:4d} ({v * 2.5 / 4096.0:.3f}V)" for v in vals)


def print_msta(d):
    print(f"--- FOC Motor Telemetry (seq={d['seq']}, uptime={d['uptime_ms']} ms, adc_cnt={d['adc_cnt']}) ---")
    print(f"  Status: MX_EN={int(d['mx_en_req'])} DRV_READY={int(d['drv_ready'])} "
          f"nFAULT_RAW={int(d['nfault_raw'])} FAULT_LATCH={int(d['fault_latched'])} "
          f"PWM_EN={int(d['pwm_global_en'])} MOTOR_MASK=0b{d['motor_en']:03b}")
    print(f"  DRV8304 FAULT_STATUS_1 : M1(U34)=0x{d['fault1'][0]:03X}  M2(U38)=0x{d['fault1'][1]:03X}  M3(U42)=0x{d['fault1'][2]:03X}")
    print(f"  DRV8304 OCP_CTRL(0x05) : M1(U34)=0x{d['ocp'][0]:03X}  M2(U38)=0x{d['ocp'][1]:03X}  M3(U42)=0x{d['ocp'][2]:03X}  (expected 0x345 = 400ns DT)")
    print(f"  DRV8304 CSA_CTRL(0x06) : M1(U34)=0x{d['csa'][0]:03X}  M2(U38)=0x{d['csa'][1]:03X}  M3(U42)=0x{d['csa'][2]:03X}  (expected 0x283 = 20V/V)  last_spi=0x{d['spi_last']:03X}")
    print(f"  MCP3208 U66 M1 SOA/B/C : {fmt_so(d['m1_so'])}")
    print(f"  MCP3208 U68 M2 SOA/B/C : {fmt_so(d['m2_so'])}")
    print(f"  MCP3208 U69 M3 SOA/B/C : {fmt_so(d['m3_so'])}")


def main():
    ap = argparse.ArgumentParser(description="EcoFlexAI T120 Live FOC Motor & ADC Tester")
    ap.add_argument("--ip", default="192.168.1.50")
    ap.add_argument("--port", type=int, default=5000)
    ap.add_argument("--bind", default="192.168.1.129")
    ap.add_argument("--enable", action="store_true", help="Send MEN1 (wake DRV8304s, PWM stays OFF)")
    ap.add_argument("--disable", action="store_true", help="Send MEN0 (sleep DRV8304s, PWM OFF)")
    ap.add_argument("--clear", action="store_true", help="Send MCLR (clear latched faults)")
    ap.add_argument("--poll", type=int, default=1, help="Number of MSTA polls")
    args = ap.parse_args()

    s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    s.settimeout(3.0)
    if args.bind:
        s.bind((args.bind, 0))
    s.connect((args.ip, args.port))

    try:
        if args.disable:
            print("Sending MEN0 (Safe Sleep / E-Stop)...")
            print_msta(query_msta(s, b"MEN0"))
        if args.enable:
            print("Sending MEN1 (Wake U34/U38/U42 + SPI Auto-Init, PWM=OFF)...")
            query_msta(s, b"MEN1")
            time.sleep(0.05)  # Wait 50 ms for 1.5 ms tWAKE + SPI init + poll
        if args.clear:
            print("Sending MCLR (Clear Faults)...")
            query_msta(s, b"MCLR")
            time.sleep(0.02)

        for i in range(args.poll):
            print_msta(query_msta(s, b"MSTA"))
            if i + 1 < args.poll:
                time.sleep(0.2)
    finally:
        s.close()


if __name__ == "__main__":
    main()
