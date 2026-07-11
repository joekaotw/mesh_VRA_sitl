#!/usr/bin/env python3
"""
VRA mission generator (PoC)

Input : prescription map GeoTIFF (spray rate, e.g. L/ha) + field boundary GeoJSON
Output: one QGroundControl .plan file per drone

Pipeline:
  1. Project field boundary to local UTM.
  2. Generate boustrophedon (lawnmower) sweep lines spaced by --spray-width.
  3. Split sweep lines into contiguous blocks, one block per drone,
     so each drone works its own half of the field.
  4. Sample the prescription raster along each line every --sample-step m,
     merge consecutive samples with the same rate into segments.
  5. Emit waypoints; before each segment insert DO_SET_SERVO with a PWM
     proportional to the prescribed rate (pump/valve control).
  6. Wrap with TAKEOFF / DO_CHANGE_SPEED at the start and pump-off + RTL
     at the end. Write QGC .plan JSON (ArduPilot firmware type).

Example:
  python3 vra_mission_gen.py \
      --prescription prescription.tif \
      --boundary field_boundary.geojson \
      --drones 2 --spray-width 5 --alt 3 --speed 5 --heading 90
"""
import argparse
import json
import math
import os

import numpy as np
import rasterio
import pyproj
from shapely import affinity
from shapely.geometry import shape, LineString, Point, MultiLineString
from shapely.ops import transform as shp_transform

# MAVLink commands
CMD_TAKEOFF = 22
CMD_WAYPOINT = 16
CMD_RTL = 20
CMD_DO_SET_SERVO = 183
CMD_DO_CHANGE_SPEED = 178

FRAME_GLOBAL_REL_ALT = 3
FRAME_MISSION = 2


# ---------------------------------------------------------------- geometry

def utm_crs_for(lon, lat):
    zone = int((lon + 180) // 6) + 1
    epsg = 32600 + zone if lat >= 0 else 32700 + zone
    return pyproj.CRS.from_epsg(epsg)


def sweep_lines(poly_utm, spacing, heading_deg):
    """Boustrophedon lines inside poly_utm along `heading_deg` (deg from north).

    Returns list of LineString ordered across the field, direction alternating.
    """
    rot_deg = 90.0 - heading_deg          # rotate so lines are horizontal
    origin = poly_utm.centroid
    poly_r = affinity.rotate(poly_utm, rot_deg, origin=origin)

    minx, miny, maxx, maxy = poly_r.bounds
    lines_r = []
    y = miny + spacing / 2.0
    while y <= maxy:
        cut = LineString([(minx - 10, y), (maxx + 10, y)]).intersection(poly_r)
        parts = []
        if isinstance(cut, LineString) and cut.length > 0:
            parts = [cut]
        elif isinstance(cut, MultiLineString):
            parts = [g for g in cut.geoms if g.length > 0]
        for p in parts:
            lines_r.append((y, p))
        y += spacing

    lines_r.sort(key=lambda t: t[0])

    out = []
    for i, (_, line) in enumerate(lines_r):
        coords = list(line.coords)
        coords.sort(key=lambda c: c[0])          # west->east in rotated frame
        if i % 2 == 1:
            coords.reverse()                      # alternate direction
        out.append(affinity.rotate(LineString(coords), -rot_deg, origin=origin))
    return out


def split_blocks(lines, n):
    """Split ordered sweep lines into n contiguous blocks (one per drone)."""
    k, r = divmod(len(lines), n)
    blocks, i = [], 0
    for d in range(n):
        size = k + (1 if d < r else 0)
        blocks.append(lines[i:i + size])
        i += size
    return blocks


# ---------------------------------------------------------------- sampling

class Prescription:
    def __init__(self, path, utm_crs):
        self.ds = rasterio.open(path)
        self.nodata = self.ds.nodata
        self.to_raster = pyproj.Transformer.from_crs(
            utm_crs, self.ds.crs, always_xy=True).transform
        band = self.ds.read(1)
        valid = band[~np.isclose(band, self.nodata)] if self.nodata is not None else band
        self.rate_min = float(valid.min())
        self.rate_max = float(valid.max())

    def rate_at(self, pts_utm):
        pts = [self.to_raster(x, y) for x, y in pts_utm]
        vals = []
        for v in self.ds.sample(pts):
            r = float(v[0])
            if self.nodata is not None and math.isclose(r, self.nodata):
                r = 0.0
            vals.append(max(r, 0.0))
        return vals


def rate_to_pwm(rate, p, pwm_off, pwm_min, pwm_max, pwm_step=100):
    """Map spray rate to servo PWM. rate<=0 -> pump off."""
    if rate <= 0:
        return pwm_off
    if p.rate_max <= p.rate_min:
        return pwm_max
    t = (rate - p.rate_min) / (p.rate_max - p.rate_min)
    pwm = pwm_min + t * (pwm_max - pwm_min)
    if pwm_step > 1:                      # quantize so segments can merge
        pwm = round(pwm / pwm_step) * pwm_step
    return int(max(pwm_min, min(pwm, pwm_max)))


def line_segments(line, p, step, pwm_args):
    """Split one sweep line into (pwm, end_point_utm) segments by sampled rate."""
    n = max(int(math.ceil(line.length / step)), 1)
    ds = [line.length * (i + 0.5) / n for i in range(n)]        # midpoints
    mids = [line.interpolate(d) for d in ds]
    pwms = [rate_to_pwm(r, p, *pwm_args)
            for r in p.rate_at([(pt.x, pt.y) for pt in mids])]

    segs = []
    for i in range(n):
        end = line.interpolate(line.length * (i + 1) / n)
        if segs and segs[-1][0] == pwms[i]:
            segs[-1] = (pwms[i], end)            # merge same-rate steps
        else:
            segs.append((pwms[i], end))
    return segs


def estimate_volume(block, p, step, width):
    """Estimated liquid volume (L) to spray one drone's block."""
    vol = 0.0
    for line in block:
        n = max(int(math.ceil(line.length / step)), 1)
        mids = [line.interpolate(line.length * (i + 0.5) / n) for i in range(n)]
        rates = p.rate_at([(pt.x, pt.y) for pt in mids])
        seg = line.length / n
        vol += sum(r * seg * width / 10000.0 for r in rates)   # L/ha * m2 / 1e4
    return vol


# ---------------------------------------------------------------- plan build

def item(jid, cmd, frame, params):
    return {"autoContinue": True, "command": cmd, "doJumpId": jid,
            "frame": frame, "params": params, "type": "SimpleItem"}


def build_plan(lines, p, args, to_wgs, pwm_args):
    def ll(pt):
        lon, lat = to_wgs(pt.x, pt.y)
        return lat, lon

    items, jid = [], 1
    home_lat, home_lon = ll(Point(lines[0].coords[0]))

    items.append(item(jid, CMD_TAKEOFF, FRAME_GLOBAL_REL_ALT,
                      [0, 0, 0, None, home_lat, home_lon, args.alt])); jid += 1
    items.append(item(jid, CMD_DO_CHANGE_SPEED, FRAME_MISSION,
                      [1, args.speed, -1, 0, 0, 0, 0])); jid += 1

    last_pwm = None
    for line in lines:
        lat, lon = ll(Point(line.coords[0]))
        if last_pwm != args.pwm_off:              # pump off while transiting
            items.append(item(jid, CMD_DO_SET_SERVO, FRAME_MISSION,
                              [args.servo, args.pwm_off, 0, 0, 0, 0, 0])); jid += 1
            last_pwm = args.pwm_off
        items.append(item(jid, CMD_WAYPOINT, FRAME_GLOBAL_REL_ALT,
                          [0, 0, 0, None, lat, lon, args.alt])); jid += 1

        for pwm, end in line_segments(line, p, args.sample_step, pwm_args):
            if pwm != last_pwm:
                items.append(item(jid, CMD_DO_SET_SERVO, FRAME_MISSION,
                                  [args.servo, pwm, 0, 0, 0, 0, 0])); jid += 1
                last_pwm = pwm
            elat, elon = ll(end)
            items.append(item(jid, CMD_WAYPOINT, FRAME_GLOBAL_REL_ALT,
                              [0, 0, 0, None, elat, elon, args.alt])); jid += 1

    items.append(item(jid, CMD_DO_SET_SERVO, FRAME_MISSION,
                      [args.servo, args.pwm_off, 0, 0, 0, 0, 0])); jid += 1
    items.append(item(jid, CMD_RTL, FRAME_MISSION, [0, 0, 0, 0, 0, 0, 0]))

    return {
        "fileType": "Plan",
        "version": 1,
        "groundStation": "QGroundControl",
        "geoFence": {"circles": [], "polygons": [], "version": 2},
        "rallyPoints": {"points": [], "version": 2},
        "mission": {
            "version": 2,
            "firmwareType": 12,                 # ArduPilot
            "vehicleType": 2,                   # multirotor
            "cruiseSpeed": args.speed,
            "hoverSpeed": args.speed,
            "globalPlanAltitudeMode": 1,
            "plannedHomePosition": [home_lat, home_lon, 0],
            "items": items,
        },
    }


# ---------------------------------------------------------------- main

def main():
    ap = argparse.ArgumentParser(description="VRA mission generator (PoC)")
    ap.add_argument("--prescription", required=True, help="prescription GeoTIFF")
    ap.add_argument("--boundary", required=True, help="field boundary GeoJSON")
    ap.add_argument("--drones", type=int, default=2)
    ap.add_argument("--spray-width", type=float, default=5.0, help="m")
    ap.add_argument("--alt", type=float, default=3.0, help="AGL m")
    ap.add_argument("--speed", type=float, default=5.0, help="m/s")
    ap.add_argument("--heading", type=float, default=90.0,
                    help="sweep line direction, deg from north (90 = E-W)")
    ap.add_argument("--sample-step", type=float, default=10.0,
                    help="prescription sampling interval along line, m")
    ap.add_argument("--servo", type=int, default=9, help="pump servo number (AUX1=9)")
    ap.add_argument("--pwm-off", type=int, default=1000)
    ap.add_argument("--pwm-min", type=int, default=1200)
    ap.add_argument("--pwm-max", type=int, default=1900)
    ap.add_argument("--pwm-step", type=int, default=100,
                    help="PWM quantization step; coarser = fewer waypoints")
    ap.add_argument("--tank", type=float, default=15.0,
                    help="tank capacity per drone, L")
    default_prefix = os.path.normpath(os.path.join(
        os.path.dirname(os.path.abspath(__file__)), "..", "missions", "mission_drone"))
    ap.add_argument("--out-prefix", default=default_prefix)
    args = ap.parse_args()

    with open(args.boundary) as f:
        gj = json.load(f)
    poly_wgs = shape(gj["features"][0]["geometry"])

    c = poly_wgs.centroid
    utm = utm_crs_for(c.x, c.y)
    wgs = pyproj.CRS.from_epsg(4326)
    to_utm = pyproj.Transformer.from_crs(wgs, utm, always_xy=True).transform
    to_wgs = pyproj.Transformer.from_crs(utm, wgs, always_xy=True).transform
    poly_utm = shp_transform(to_utm, poly_wgs)

    lines = sweep_lines(poly_utm, args.spray_width, args.heading)
    if not lines:
        raise SystemExit("no sweep lines generated - check boundary / spray width")

    p = Prescription(args.prescription, utm)
    pwm_args = (args.pwm_off, args.pwm_min, args.pwm_max, args.pwm_step)

    print(f"field area      : {poly_utm.area/10000:.2f} ha")
    print(f"sweep lines     : {len(lines)} @ {args.spray_width} m spacing")
    print(f"rate range      : {p.rate_min:.1f} - {p.rate_max:.1f} "
          f"-> PWM {args.pwm_min}-{args.pwm_max} (off={args.pwm_off})")

    for i, block in enumerate(split_blocks(lines, args.drones), start=1):
        if not block:
            print(f"drone {i}: no lines assigned (field too small?)")
            continue
        plan = build_plan(block, p, args, to_wgs, pwm_args)
        path = f"{args.out_prefix}{i}.plan"
        with open(path, "w") as f:
            json.dump(plan, f, indent=2)
        n_wp = sum(1 for it in plan["mission"]["items"]
                   if it["command"] == CMD_WAYPOINT)
        n_srv = sum(1 for it in plan["mission"]["items"]
                    if it["command"] == CMD_DO_SET_SERVO)
        length = sum(l.length for l in block)
        vol = estimate_volume(block, p, args.sample_step, args.spray_width)
        refills = math.ceil(vol / args.tank) if args.tank > 0 else 0
        print(f"drone {i} (SYSID={i}): {len(block)} lines, {length:.0f} m spray path, "
              f"{n_wp} WPs, {n_srv} servo cmds -> {path}")
        print(f"         volume ~{vol:.1f} L, tank {args.tank:.0f} L "
              f"-> {refills} tank load(s)")


if __name__ == "__main__":
    main()
