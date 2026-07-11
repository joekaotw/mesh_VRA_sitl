#!/usr/bin/env python3
"""Send fake MAVLink for 2 vehicles to test vra_monitor.py without SITL."""
import os
os.environ.setdefault("MAVLINK20", "1")
import time
from pymavlink import mavutil

LAT0, LON0 = 23.7000, 120.4300

vehicles = []
for sysid, dlat, pwm_seq in (
    (1, -0.00030, [1200, 1200, 1550, 1550, 1900, 1000]),   # south half
    (2, +0.00030, [1550, 1900, 1900, 1200, 1000, 1550]),   # north half
):
    conn = mavutil.mavlink_connection(
        "udpout:127.0.0.1:14552", source_system=sysid, source_component=1)
    vehicles.append((sysid, dlat, pwm_seq, conn))

t0 = time.time()
for step in range(30):
    frac = step / 29.0
    for sysid, dlat, pwm_seq, conn in vehicles:
        conn.mav.heartbeat_send(2, 3, 81, 0, 4)   # quad, guided-ish
        lat = LAT0 + dlat
        lon = LON0 - 0.00090 + frac * 0.00180      # west -> east crossing
        conn.mav.global_position_int_send(
            int((time.time() - t0) * 1000),
            int(lat * 1e7), int(lon * 1e7),
            30000, 3000,                            # 30 m AMSL, 3 m rel
            500, 0, 0,                              # vx=5 m/s east
            9000)                                   # hdg 90 deg
        pwm = pwm_seq[min(int(frac * len(pwm_seq)), len(pwm_seq) - 1)]
        conn.mav.servo_output_raw_send(
            int((time.time() - t0) * 1e6), 0,
            1500, 1500, 1500, 1500, 1500, 1500, 1500, 1500,
            pwm, 1000, 1000, 1000, 1000, 1000, 1000, 1000)
    time.sleep(0.1)
print("fake telemetry sent")
