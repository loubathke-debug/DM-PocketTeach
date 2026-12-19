#!/usr/bin/env python3
"""
reBot B601-DM 1:1 SocketCAN 7-Axis Simulator (supports --static & --pulse-force)
"""
import argparse
import math
import select
import socket
import struct
import time

CAN_FRAME_FMT = "=IB3x8s"
CAN_FRAME_SIZE = struct.calcsize(CAN_FRAME_FMT)

MOTORS = [
    {"name": "J1",   "can_id": 0x01, "master_id": 0x0B, "p_max": 12.5, "v_max":  8.0, "t_max": 28.0, "dir": +1, "offset": -0.0322, "park_qm": -1.5034},
    {"name": "J2",   "can_id": 0x02, "master_id": 0x0C, "p_max": 12.5, "v_max":  8.0, "t_max": 28.0, "dir": +1, "offset": -1.5429, "park_qm": +0.0429},
    {"name": "J3",   "can_id": 0x03, "master_id": 0x0D, "p_max": 12.5, "v_max":  8.0, "t_max": 28.0, "dir": +1, "offset": -1.6535, "park_qm": +0.0343},
    {"name": "J4",   "can_id": 0x04, "master_id": 0x0E, "p_max": 12.5, "v_max": 30.0, "t_max": 10.0, "dir": +1, "offset": +3.1043, "park_qm": +0.0147, "wrapped": True, "raw_min": -6.0000, "raw_max": -1.5700},
    {"name": "J5",   "can_id": 0x05, "master_id": 0x0F, "p_max": 12.5, "v_max": 30.0, "t_max": 10.0, "dir": -1, "offset": +0.0711, "park_qm": +0.6248},
    {"name": "J6",   "can_id": 0x06, "master_id": 0x10, "p_max": 12.5, "v_max": 30.0, "t_max": 10.0, "dir": +1, "offset": +1.5613, "park_qm": -0.0337},
    {"name": "GRIP", "can_id": 0x07, "master_id": 0x17, "p_max": 12.5, "v_max": 30.0, "t_max": 10.0, "dir": -1, "offset": +7.1056, "park_qm": +5.4504},
]

# Observe/Park 理论重力矩 (用于模拟静止无外力状态)
PARK_GRAV_RAW = [0.0, 2.298, 6.151, -0.038, +1.272, -0.068, 0.35]

def float_to_uint(val: float, v_min: float, v_max: float, bits: int) -> int:
    val = max(v_min, min(v_max, val))
    return int(round((val - v_min) * ((1 << bits) - 1) / (v_max - v_min)))

def pack_feedback(m: dict, q_raw: float, vel: float, tau: float, err: int = 1, t_mos: int = 34, t_rotor: int = 38) -> bytes:
    p_int = float_to_uint(q_raw, -m["p_max"], m["p_max"], 16)
    v_int = float_to_uint(vel,   -m["v_max"], m["v_max"], 12)
    t_int = float_to_uint(tau,   -m["t_max"], m["t_max"], 12)
    b0 = ((err & 0x0F) << 4) | (m["can_id"] & 0x0F)
    return bytes([b0, (p_int >> 8) & 0xFF, p_int & 0xFF, (v_int >> 4) & 0xFF,
                  ((v_int & 0x0F) << 4) | ((t_int >> 8) & 0x0F), t_int & 0xFF, t_mos, t_rotor])

def main():
    parser = argparse.ArgumentParser(description="reBot B601-DM v1.2 7-Axis Simulator")
    parser.add_argument("--iface", default="can1")
    parser.add_argument("--hz", type=float, default=50.0)
    parser.add_argument("--static", action="store_true", help="Hold Observe/Park pose")
    parser.add_argument("--pulse-force", action="store_true", help="Inject gentle +/-2.5Nm J2/J3 force wave")
    args = parser.parse_args()

    sock = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
    sock.bind((args.iface,))
    sock.setblocking(False)
    print(f"[SIM] {args.iface} @ {args.hz:.1f}Hz (static={args.static}, pulse_force={args.pulse_force})")

    period = 1.0 / max(1.0, args.hz)
    t0 = time.monotonic()
    try:
        while True:
            loop_start = time.monotonic()
            t = loop_start - t0
            for idx, m in enumerate(MOTORS):
                delta = 0.0 if args.static else (0.10 * math.sin(t * 0.7 + idx * 0.5))
                qm = m["park_qm"] + delta
                q_raw = m["offset"] + m["dir"] * qm
                if m.get("wrapped"):
                    while q_raw > m["raw_max"]: q_raw -= 2.0 * math.pi
                    while q_raw < m["raw_min"]: q_raw += 2.0 * math.pi
                vel = 0.0 if args.static else (0.10 * 0.7 * math.cos(t * 0.7 + idx * 0.5))
                tau = PARK_GRAV_RAW[idx]
                if args.pulse_force and idx in (1, 2):
                    tau += 2.5 * math.sin(t * 1.5 + idx)
                payload = pack_feedback(m, q_raw, vel, tau, err=1, t_mos=35 + idx, t_rotor=39 + idx)
                try:
                    sock.send(struct.pack(CAN_FRAME_FMT, m["master_id"], 8, payload))
                except BlockingIOError:
                    pass
            while select.select([sock], [], [], 0)[0]:
                sock.recv(CAN_FRAME_SIZE)
            dt = time.monotonic() - loop_start
            if dt < period:
                time.sleep(period - dt)
    except KeyboardInterrupt:
        print("\n[SIM] Stopped.")
    finally:
        sock.close()

if __name__ == "__main__":
    main()
