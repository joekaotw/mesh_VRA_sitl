#!/usr/bin/env python3
"""
Post-flight VRA review (PoC)

Parses a SITL flight log (MAVLink .tlog, or ArduPilot dataflash .bin),
reconstructs the as-applied spray track, correlates it against the
prescription map, and renders a static, self-contained HTML report:
prescription basemap + flight track (colour = applied rate, red ring =
deviation) with a scrubber, summary stats, and an event timeline.

Supported formats
------------------
--log *.tlog / *.mavlink   MAVLink telemetry log (as saved by QGroundControl
                           or MAVProxy). Uses GLOBAL_POSITION_INT,
                           SERVO_OUTPUT_RAW, HEARTBEAT, MISSION_CURRENT -
                           the exact messages vra_monitor.py consumes live.
                           This is the primary, fully-tested path.

--log *.bin / *.BIN        ArduPilot dataflash log (the file SITL writes by
                           default under ./logs/ next to sim_vehicle.py).
                           Uses GPS, RCOU, MODE, CMD messages. Field names
                           are stable across recent ArduCopter versions,
                           but this path has NOT been validated in this
                           environment against a real captured log (no
                           ArduPilot build here) - treat as best-effort and
                           sanity-check the first report against QGC's own
                           plot before trusting it operationally.

Usage:
  python3 src/post_flight_review.py \
      --log flight.tlog \
      --prescription data/prescription.tif \
      --boundary data/field_boundary.geojson \
      --out report.html
"""
import argparse
import json
import math
import os

import numpy as np
import rasterio
import rasterio.warp
import pyproj
from pymavlink import mavutil

MODE_NAMES = {0: "STABILIZE", 3: "AUTO", 4: "GUIDED", 6: "RTL"}


# ---------------------------------------------------------------- prescription

class Prescription:
    def __init__(self, path):
        self.ds = rasterio.open(path)
        band = self.ds.read(1).astype(float)
        nod = self.ds.nodata
        mask = np.isclose(band, nod) if nod is not None else np.zeros_like(band, bool)
        valid = band[~mask]
        self.rate_min = float(valid.min())
        self.rate_max = float(valid.max())
        self.band = band
        self.mask = mask
        self.to_raster = pyproj.Transformer.from_crs(
            "EPSG:4326", self.ds.crs, always_xy=True).transform
        self.bounds_wgs = rasterio.warp.transform_bounds(
            self.ds.crs, "EPSG:4326", *self.ds.bounds)

    def at(self, lat, lon):
        x, y = self.to_raster(lon, lat)
        try:
            val = float(next(self.ds.sample([(x, y)]))[0])
        except Exception:
            return None
        if self.ds.nodata is not None and math.isclose(val, self.ds.nodata):
            return None
        return val if val > 0 else None

    def grid_payload(self, boundary):
        vals = np.where(self.mask, None, np.round(self.band, 2))
        return {"bounds": list(self.bounds_wgs), "values": vals.tolist(),
                "rate_min": self.rate_min, "rate_max": self.rate_max,
                "boundary": boundary}


def pwm_to_rate(pwm, p, pwm_off, pwm_min, pwm_max):
    if pwm <= pwm_off + 50:
        return 0.0
    if p.rate_max <= p.rate_min:
        return p.rate_max if pwm >= pwm_max else 0.0
    t = (pwm - pwm_min) / (pwm_max - pwm_min)
    return p.rate_min + max(min(t, 1.2), 0.0) * (p.rate_max - p.rate_min)


# ---------------------------------------------------------------- log parsing

def parse_tlog(path, servo):
    """Standard MAVLink telemetry log - same messages vra_monitor.py uses live."""
    conn = mavutil.mavlink_connection(path, robust_parsing=True)
    samples, events = [], []
    t0 = None
    mode, armed, mseq = None, False, 0
    pwm = 1000

    while True:
        msg = conn.recv_match(blocking=False)
        if msg is None:
            break
        t = msg._timestamp
        if t0 is None:
            t0 = t
        rel_t = t - t0
        mtype = msg.get_type()

        if mtype == "HEARTBEAT":
            new_mode = msg.custom_mode
            new_armed = bool(msg.base_mode & 128)
            if new_mode != mode:
                events.append((rel_t, f"模式 -> {MODE_NAMES.get(new_mode, new_mode)}"))
                mode = new_mode
            if new_armed != armed:
                events.append((rel_t, "解鎖" if new_armed else "上鎖"))
                armed = new_armed
        elif mtype == "MISSION_CURRENT":
            if msg.seq != mseq:
                mseq = msg.seq
                events.append((rel_t, f"任務序號 -> #{mseq}"))
        elif mtype == "SERVO_OUTPUT_RAW":
            pwm = int(getattr(msg, f"servo{servo}_raw", 0) or 0)
        elif mtype == "GLOBAL_POSITION_INT":
            samples.append({
                "t": rel_t, "lat": msg.lat / 1e7, "lon": msg.lon / 1e7,
                "alt": msg.relative_alt / 1000.0, "pwm": pwm,
                "mode": mode, "armed": armed, "mseq": mseq,
            })
    return samples, events


def parse_dataflash(path, servo):
    """ArduPilot dataflash .bin - best-effort, see module docstring caveat."""
    conn = mavutil.mavlink_connection(path, robust_parsing=True, dialect="ardupilotmega")
    samples, events = [], []
    t0 = None
    mode, armed, mseq = None, False, 0
    pwm = 1000
    warned = set()

    def field(msg, *names, default=None):
        for n in names:
            if hasattr(msg, n):
                return getattr(msg, n)
        key = (msg.get_type(), names)
        if key not in warned:
            warned.add(key)
            print(f"[warn] {msg.get_type()}: none of {names} present, using default")
        return default

    while True:
        msg = conn.recv_match(blocking=False)
        if msg is None:
            break
        t = getattr(msg, "TimeUS", None)
        t = (t / 1e6) if t is not None else getattr(msg, "TimeMS", 0) / 1000.0
        if t0 is None:
            t0 = t
        rel_t = t - t0
        mtype = msg.get_type()

        if mtype == "MODE":
            raw = field(msg, "Mode", "ModeNum", default=mode)
            new_mode = raw if isinstance(raw, int) else MODE_NAMES.get(raw, raw)
            name = raw if isinstance(raw, str) else MODE_NAMES.get(raw, raw)
            if raw != mode:
                events.append((rel_t, f"模式 -> {name}"))
                mode = raw
        elif mtype in ("ARM", "EV"):
            state = field(msg, "ArmState")
            if state is not None:
                new_armed = bool(state)
                if new_armed != armed:
                    events.append((rel_t, "解鎖" if new_armed else "上鎖"))
                    armed = new_armed
        elif mtype == "CMD":
            cnum = field(msg, "CNum", "CTot")
            if cnum is not None and cnum != mseq:
                mseq = cnum
                events.append((rel_t, f"任務序號 -> #{mseq}"))
        elif mtype == "RCOU":
            pwm = int(field(msg, f"C{servo}", f"Chan{servo}", default=pwm) or pwm)
        elif mtype == "GPS":
            lat = field(msg, "Lat")
            lon = field(msg, "Lng", "Lon")
            if lat is None or lon is None:
                continue
            # some log versions store raw int32 (deg*1e7) rather than pre-scaled degrees
            if abs(lat) > 1000:
                lat, lon = lat / 1e7, lon / 1e7
            alt = field(msg, "Alt", default=0.0)
            # infer armed from motion if no ARM message was found in this log
            if not armed and abs(field(msg, "Spd", default=0.0) or 0) > 0.3:
                armed = True
            samples.append({
                "t": rel_t, "lat": lat, "lon": lon, "alt": alt, "pwm": pwm,
                "mode": mode, "armed": armed, "mseq": mseq,
            })
    return samples, events


# ---------------------------------------------------------------- analysis

def haversine_m(lat1, lon1, lat2, lon2):
    R = 6371000.0
    p1, p2 = math.radians(lat1), math.radians(lat2)
    dp, dl = math.radians(lat2 - lat1), math.radians(lon2 - lon1)
    a = math.sin(dp / 2) ** 2 + math.cos(p1) * math.cos(p2) * math.sin(dl / 2) ** 2
    return 2 * R * math.asin(min(1.0, math.sqrt(a)))


def analyze(samples, p, args):
    track, dist_sprayed, vol = [], 0.0, 0.0
    n_dev = n_spray_samples = 0
    prev = None
    for s in samples:
        applied = round(pwm_to_rate(s["pwm"], p, args.pwm_off, args.pwm_min, args.pwm_max), 2)
        prescribed = p.at(s["lat"], s["lon"])
        deviation = False
        if applied > 0:
            n_spray_samples += 1
            if prescribed is None:
                deviation = True
            elif abs(applied - prescribed) / prescribed > args.tol:
                deviation = True
            if deviation:
                n_dev += 1
        if prev is not None and applied > 0:
            d = haversine_m(prev["lat"], prev["lon"], s["lat"], s["lon"])
            dist_sprayed += d
            vol += applied * d * args.spray_width / 10000.0
        track.append({**s, "applied": applied, "prescribed": prescribed,
                      "deviation": deviation})
        prev = s

    duration = track[-1]["t"] - track[0]["t"] if len(track) > 1 else 0.0
    compliance = (1 - n_dev / n_spray_samples) * 100 if n_spray_samples else None
    area_ha = dist_sprayed * args.spray_width / 10000.0
    return track, {
        "duration_s": duration, "distance_sprayed_m": dist_sprayed,
        "area_ha": area_ha, "volume_l": vol, "compliance_pct": compliance,
        "n_samples": len(track), "n_spray_samples": n_spray_samples,
        "n_deviation_samples": n_dev,
        "refill_loads": math.ceil(vol / args.tank) if args.tank > 0 else None,
    }


# ---------------------------------------------------------------- report

TEMPLATE = """<!doctype html>
<html lang="zh-Hant"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>VRA 飛行報告</title>
<style>
:root{
  --bg:#16180F; --panel:#1E2214; --line:#343B22;
  --ink:#E8EBDD; --dim:#9AA37F; --ok:#8FD14F; --warn:#FF5D3A;
}
*{box-sizing:border-box;margin:0}
body{background:var(--bg);color:var(--ink);font:14px/1.4 system-ui,"Noto Sans TC",sans-serif;
  display:flex;flex-wrap:wrap;min-height:100vh}
#mapwrap{flex:2 1 480px;position:relative;min-height:420px}
canvas{position:absolute;inset:0;width:100%;height:100%}
#side{flex:1 1 300px;background:var(--panel);border-left:1px solid var(--line);
  padding:16px;max-height:100vh;overflow-y:auto}
h1{font-size:13px;letter-spacing:.16em;color:var(--dim);text-transform:uppercase;margin-bottom:12px}
.stat{display:flex;justify-content:space-between;padding:6px 0;border-bottom:1px solid var(--line);
  font-size:13px}
.stat b{font-family:ui-monospace,Menlo,monospace;font-weight:600}
.stat b.warn{color:var(--warn)}.stat b.ok{color:var(--ok)}
#scrubwrap{position:absolute;left:12px;right:12px;bottom:12px;background:rgba(22,24,15,.88);
  border:1px solid var(--line);border-radius:8px;padding:10px 12px}
#scrub{width:100%}
#tlabel{font-size:11px;color:var(--dim);display:flex;justify-content:space-between}
#log{margin-top:14px;font-size:11.5px;color:var(--dim);font-family:ui-monospace,Menlo,monospace;
  line-height:1.6;max-height:260px;overflow-y:auto;border-top:1px solid var(--line);padding-top:8px}
.ev-t{color:#6D7A8C}
</style></head><body>
<div id="mapwrap"><canvas id="cv"></canvas>
  <div id="scrubwrap"><input type="range" id="scrub" min="0" max="1000" value="1000">
    <div id="tlabel"><span id="tnow">全程</span><span id="tmax"></span></div>
  </div></div>
<div id="side"><h1>VRA 飛行報告</h1><div id="stats"></div>
  <h1 style="margin-top:16px">事件時間軸</h1><div id="log"></div></div>
<script>
const DATA = __DATA_JSON__;
const grid = DATA.grid, track = DATA.track, events = DATA.events, stats = DATA.stats;
const cv=document.getElementById('cv'),ctx=cv.getContext('2d');
const cmap=t=>{
  const s=[[0,[57,166,80]],[0.5,[238,205,90]],[1,[209,66,48]]];
  t=Math.max(0,Math.min(1,t));
  for(let i=1;i<s.length;i++)if(t<=s[i][0]){
    const f=(t-s[i-1][0])/(s[i][0]-s[i-1][0]),a=s[i-1][1],b=s[i][1];
    return `rgb(${a.map((v,j)=>Math.round(v+f*(b[j]-v))).join(',')})`}
  return 'rgb(209,66,48)'};
function proj(){
  const[w,s,e,n]=grid.bounds,latc=(s+n)/2,kx=Math.cos(latc*Math.PI/180);
  const W=cv.width,H=cv.height,pw=(e-w)*kx,ph=n-s;
  const sc=Math.min(W*0.84/pw,H*0.84/ph);
  const ox=(W-pw*sc)/2,oy=(H-ph*sc)/2;
  return(lon,lat)=>[ox+(lon-w)*kx*sc,oy+(n-lat)*sc]}
function draw(upTo){
  cv.width=cv.clientWidth*devicePixelRatio;cv.height=cv.clientHeight*devicePixelRatio;
  ctx.fillStyle='#16180F';ctx.fillRect(0,0,cv.width,cv.height);
  const p=proj(),[w,s,e,n]=grid.bounds;
  const rows=grid.values.length,cols=grid.values[0].length;
  const dlon=(e-w)/cols,dlat=(n-s)/rows;
  for(let r=0;r<rows;r++)for(let c=0;c<cols;c++){
    const v=grid.values[r][c];if(v==null)continue;
    const[x0,y0]=p(w+c*dlon,n-r*dlat),[x1,y1]=p(w+(c+1)*dlon,n-(r+1)*dlat);
    ctx.fillStyle=cmap((v-grid.rate_min)/(grid.rate_max-grid.rate_min||1));
    ctx.fillRect(x0,y0,x1-x0+0.6,y1-y0+0.6)}
  ctx.strokeStyle='#E8EBDD';ctx.lineWidth=1.5*devicePixelRatio;ctx.setLineDash([6,5]);
  ctx.beginPath();grid.boundary.forEach((ll,i)=>{
    const[x,y]=p(ll[0],ll[1]);i?ctx.lineTo(x,y):ctx.moveTo(x,y)});
  ctx.closePath();ctx.stroke();ctx.setLineDash([]);
  for(let i=0;i<track.length && i<=upTo;i++){
    const pt=track[i],[x,y]=p(pt.lon,pt.lat);
    ctx.fillStyle=pt.applied<=0?'#3A3F2C':cmap((pt.applied-grid.rate_min)/(grid.rate_max-grid.rate_min||1));
    ctx.beginPath();ctx.arc(x,y,2.4*devicePixelRatio,0,7);ctx.fill();
    if(pt.deviation){ctx.strokeStyle='#FF5D3A';ctx.lineWidth=1.3*devicePixelRatio;ctx.stroke()}}
  if(upTo>=0 && upTo<track.length){
    const pt=track[Math.min(upTo,track.length-1)],[x,y]=p(pt.lon,pt.lat);
    ctx.fillStyle='#E8EBDD';ctx.beginPath();ctx.arc(x,y,5*devicePixelRatio,0,7);ctx.fill()}}
function fmtT(s){const m=Math.floor(s/60),r=Math.round(s%60);return `${m}:${String(r).padStart(2,'0')}`}
function statRow(label,val,cls){return `<div class="stat"><span>${label}</span><b class="${cls||''}">${val}</b></div>`}
document.getElementById('stats').innerHTML =
  statRow('飛行時長', fmtT(stats.duration_s)) +
  statRow('噴灑距離', stats.distance_sprayed_m.toFixed(0)+' m') +
  statRow('覆蓋面積(估)', stats.area_ha.toFixed(2)+' ha') +
  statRow('用藥量(估)', stats.volume_l.toFixed(1)+' L' +
    (stats.refill_loads!=null?` (${stats.refill_loads} 箱)`:'')) +
  statRow('合規率', stats.compliance_pct!=null?stats.compliance_pct.toFixed(1)+'%':'—',
    stats.compliance_pct!=null && stats.compliance_pct<85?'warn':'ok') +
  statRow('偏差取樣點', stats.n_deviation_samples+' / '+stats.n_spray_samples,
    stats.n_deviation_samples>0?'warn':'ok');
document.getElementById('log').innerHTML = events.map(e=>
  `<div><span class="ev-t">[${fmtT(e[0])}]</span> ${e[1]}</div>`).join('');
document.getElementById('tmax').textContent = fmtT(track.length?track[track.length-1].t:0);
const scrub = document.getElementById('scrub');
function render(){
  const upTo = Math.round(scrub.value/1000*(track.length-1));
  document.getElementById('tnow').textContent =
    scrub.value>=1000 ? '全程' : fmtT(track[upTo]?.t||0);
  draw(scrub.value>=1000?track.length-1:upTo)}
scrub.addEventListener('input', render);
addEventListener('resize', render);
render();
</script></body></html>"""


def main():
    ap = argparse.ArgumentParser(description="Post-flight VRA review report")
    ap.add_argument("--log", required=True, help=".tlog (recommended) or .bin")
    ap.add_argument("--prescription", required=True)
    ap.add_argument("--boundary", required=True)
    ap.add_argument("--out", default="report.html")
    ap.add_argument("--servo", type=int, default=9)
    ap.add_argument("--pwm-off", type=int, default=1000)
    ap.add_argument("--pwm-min", type=int, default=1200)
    ap.add_argument("--pwm-max", type=int, default=1900)
    ap.add_argument("--tol", type=float, default=0.15)
    ap.add_argument("--spray-width", type=float, default=5.0)
    ap.add_argument("--tank", type=float, default=15.0)
    args = ap.parse_args()

    ext = os.path.splitext(args.log)[1].lower()
    if ext in (".bin",):
        print("[info] dataflash .bin path is best-effort / not validated in this "
              "sandbox against a real captured log - sanity check the report.")
        samples, events = parse_dataflash(args.log, args.servo)
    else:
        samples, events = parse_tlog(args.log, args.servo)

    if not samples:
        raise SystemExit(f"no position samples parsed from {args.log} "
                          f"(wrong format, or --servo mismatch?)")

    with open(args.boundary) as f:
        boundary = json.load(f)["features"][0]["geometry"]["coordinates"][0]
    p = Prescription(args.prescription)
    track, stats = analyze(samples, p, args)

    data_json = json.dumps({
        "grid": p.grid_payload(boundary), "track": track,
        "events": events, "stats": stats,
    }).replace("</script", "<\\/script")
    html = TEMPLATE.replace("__DATA_JSON__", data_json)
    with open(args.out, "w") as f:
        f.write(html)

    print(f"samples parsed   : {len(samples)}")
    print(f"duration         : {stats['duration_s']:.0f} s")
    print(f"distance sprayed : {stats['distance_sprayed_m']:.0f} m")
    print(f"area (est)       : {stats['area_ha']:.2f} ha")
    print(f"volume (est)     : {stats['volume_l']:.1f} L"
          + (f" -> {stats['refill_loads']} tank load(s)" if stats['refill_loads'] else ""))
    if stats["compliance_pct"] is not None:
        print(f"compliance       : {stats['compliance_pct']:.1f}% "
              f"({stats['n_deviation_samples']}/{stats['n_spray_samples']} deviation samples)")
    print(f"report           -> {args.out}")


if __name__ == "__main__":
    main()
