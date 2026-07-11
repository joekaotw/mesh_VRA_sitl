#!/usr/bin/env python3
"""
Minimal fake copter for testing the vra_monitor supervisor without SITL.

Flies a serpentine "mission" across the test field in AUTO, sprays
(servo9=1900) while on a mission leg, and responds to the supervisor's
commands: DO_SET_MODE (RTL/GUIDED/AUTO), ARM_DISARM, NAV_TAKEOFF,
MISSION_SET_CURRENT. RTL flies home, lands, disarms.

Usage: python3 fake_vehicle.py [sysid] [monitor_port]
"""
import os
os.environ.setdefault("MAVLINK20", "1")
import math
import sys
import time

from pymavlink import mavutil

MODE_STAB, MODE_AUTO, MODE_GUIDED, MODE_RTL = 0, 3, 4, 6
HOME = (23.7000, 120.4300)
DEG_LAT = 1.0 / 111320.0
DEG_LON = 1.0 / (111320.0 * math.cos(math.radians(HOME[0])))

# serpentine mission in metres relative to home (E, N); WP0 = home/takeoff
MISSION_M = [(0, 0), (-90, -30), (90, -30), (90, -15), (-90, -15),
             (-90, 0), (90, 0), (90, 15), (-90, 15), (-90, 30), (90, 30)]

SPEED = 5.0      # m/s
CLIMB = 1.0      # m/s
DT = 0.1


def to_ll(e, n):
    return HOME[0] + n * DEG_LAT, HOME[1] + e * DEG_LON


def main():
    sysid = int(sys.argv[1]) if len(sys.argv) > 1 else 1
    port = int(sys.argv[2]) if len(sys.argv) > 2 else 14552
    conn = mavutil.mavlink_connection(
        f"udpout:127.0.0.1:{port}", source_system=sysid, source_component=1)

    e, n, alt = 0.0, 0.0, 0.0
    mode, armed = MODE_STAB, False
    seq, tgt_alt = 1, 0.0
    hdg = 90.0
    servo9 = 1000                 # 真實 servo 狀態:換模式不會自動歸零
    t_hb = t_pos = 0.0
    print(f"[fake UAV {sysid}] ready (mission WPs: {len(MISSION_M) - 1})")

    # begin airborne mid-mission for a fast test: AUTO, armed, at WP1
    mode, armed, alt, tgt_alt = MODE_AUTO, True, 3.0, 3.0

    while True:
        # ---- handle supervisor commands
        while True:
            m = conn.recv_match(blocking=False)
            if m is None:
                break
            t = m.get_type()
            if t == "COMMAND_LONG" and m.target_system == sysid:
                if m.command == 176:                      # DO_SET_MODE
                    mode = int(m.param2)
                    print(f"[fake UAV {sysid}] mode -> {mode}")
                elif m.command == 400:                    # ARM_DISARM
                    armed = m.param1 > 0.5
                    print(f"[fake UAV {sysid}] armed -> {armed}")
                elif m.command == 22:                     # NAV_TAKEOFF
                    tgt_alt = m.param7
                    print(f"[fake UAV {sysid}] takeoff to {tgt_alt} m")
                elif m.command == 183 and int(m.param1) == 9:   # DO_SET_SERVO
                    servo9 = int(m.param2)
                    print(f"[fake UAV {sysid}] servo9 -> {servo9}")
            elif t == "MISSION_SET_CURRENT" and m.target_system == sysid:
                seq = m.seq
                print(f"[fake UAV {sysid}] mission current -> #{seq}")

        # ---- dynamics
        spraying = False
        if armed:
            if mode == MODE_GUIDED and alt < tgt_alt:
                alt = min(alt + CLIMB * DT, tgt_alt)
            elif mode == MODE_AUTO and alt >= 0.8 * tgt_alt and seq < len(MISSION_M):
                te, tn = MISSION_M[seq]
                d = math.hypot(te - e, tn - n)
                if d < 1.0:
                    seq += 1
                else:
                    hdg = math.degrees(math.atan2(te - e, tn - n)) % 360
                    e += (te - e) / d * SPEED * DT
                    n += (tn - n) / d * SPEED * DT
                    spraying = True
                    servo9 = 1900          # 任務段的 DO_SET_SERVO 效果
            elif mode == MODE_RTL:
                d = math.hypot(e, n)
                if d > 1.0:
                    hdg = math.degrees(math.atan2(-e, -n)) % 360
                    e -= e / d * SPEED * DT
                    n -= n / d * SPEED * DT
                elif alt > 0:
                    alt = max(0.0, alt - CLIMB * DT)
                else:
                    armed = False
                    mode = MODE_STAB
                    print(f"[fake UAV {sysid}] landed & disarmed")

        # ---- telemetry
        now = time.time()
        if now - t_hb > 0.5:
            t_hb = now
            conn.mav.heartbeat_send(2, 3, 81 | (128 if armed else 0), mode, 4)
        if now - t_pos > 0.2:
            t_pos = now
            lat, lon = to_ll(e, n)
            moving = spraying or (armed and mode == MODE_RTL
                                  and math.hypot(e, n) > 1.0)
            vn = int(SPEED * 100 * math.cos(math.radians(hdg))) if moving else 0
            ve = int(SPEED * 100 * math.sin(math.radians(hdg))) if moving else 0
            conn.mav.global_position_int_send(
                int(now * 1000) & 0x7FFFFFFF,
                int(lat * 1e7), int(lon * 1e7),
                int((30 + alt) * 1000), int(alt * 1000),
                vn, ve, 0, int(hdg * 100))
            pwm = servo9 if armed else 1000
            conn.mav.servo_output_raw_send(
                int(now * 1e6) & 0x7FFFFFFF, 0,
                1500, 1500, 1500, 1500, 1500, 1500, 1500, 1500,
                pwm, 1000, 1000, 1000, 1000, 1000, 1000, 1000)
            conn.mav.mission_current_send(min(seq, len(MISSION_M) - 1))
        time.sleep(DT)


if __name__ == "__main__":
    main()
