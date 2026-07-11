#!/usr/bin/env python3
"""
VRA real-time compliance monitor + fleet supervisor (PoC)

Monitoring: listens to MAVLink from multiple vehicles, inverts pump servo PWM
back to an applied spray rate, samples the prescription raster at each vehicle
position, and serves a live dashboard (prescription map, drone positions,
applied-rate trail, prescribed-vs-applied deviation, tank & battery levels).

Supervision (closed loop): simulates tank consumption and battery drain.
When either crosses its threshold mid-mission, the supervisor
  1. records the current mission item (MISSION_CURRENT),
  2. commands RTL back to the launch point,
  3. waits for landing + disarm, "services" the vehicle (refill / battery
     swap, simulated duration --service-time),
  4. resumes: GUIDED -> arm -> takeoff -> MISSION_SET_CURRENT(saved) -> AUTO.

SITL side: each vehicle adds one extra output to this monitor, e.g.
  sim_vehicle.py -v ArduCopter -I 0 --sysid 1 -L YunlinField \
      --out udp:127.0.0.1:14550 --out udp:127.0.0.1:14552

Run:
  python3 vra_monitor.py --prescription prescription.tif \
      --boundary field_boundary.geojson
Open http://127.0.0.1:5000

PWM->rate mapping must match vra_mission_gen.py (same defaults).
Note: tank/battery here are SIMULATED from commands and time. Production
must use flow-meter and BATTERY_STATUS telemetry instead.
"""
import os
os.environ.setdefault("MAVLINK20", "1")   # servo9-16 live in MAVLink2 extensions

import argparse
import json
import math
import threading
import time

import numpy as np
import rasterio
import rasterio.warp
import pyproj
from flask import Flask, jsonify, Response
from pymavlink import mavutil

MSG_GLOBAL_POSITION_INT = 33
MSG_SERVO_OUTPUT_RAW = 36
MSG_MISSION_CURRENT = 42
CMD_SET_MESSAGE_INTERVAL = 511
CMD_DO_SET_MODE = 176
CMD_ARM_DISARM = 400
CMD_NAV_TAKEOFF = 22

# ArduCopter custom modes
MODE_AUTO = 3
MODE_GUIDED = 4
MODE_RTL = 6

ARMED_BIT = 128   # MAV_MODE_FLAG_SAFETY_ARMED in HEARTBEAT.base_mode


class DroneState:
    __slots__ = (
        "lat", "lon", "alt", "hdg", "gs", "pwm", "applied", "prescribed",
        "status", "last_seen", "tank", "batt", "last_t",
        "mode", "armed", "mseq",
        "phase", "sub", "sub_t", "resume_seq", "service_end", "reason",
        "home_lat", "home_lon",
    )

    def __init__(self, tank):
        self.lat = self.lon = None
        self.alt = self.hdg = self.gs = 0.0
        self.pwm = 0
        self.applied = 0.0
        self.prescribed = None
        self.status = "no fix"
        self.last_seen = 0.0
        self.tank = tank
        self.batt = 100.0
        self.last_t = None
        self.mode = -1
        self.armed = False
        self.mseq = 0
        self.phase = "normal"      # normal / rtl / servicing / resuming
        self.sub = ""              # resuming sub-step
        self.sub_t = 0.0
        self.resume_seq = 0
        self.service_end = 0.0
        self.reason = ""           # tank / batt
        self.home_lat = self.home_lon = None


class Monitor:
    def __init__(self, args):
        self.args = args
        self.drones = {}
        self.addr = {}             # sysid -> UDP (ip, port), for command routing
        self.lock = threading.Lock()
        self._requested = set()
        self.conn = None
        self.log = []              # supervisor event log for the dashboard

        self.ds = rasterio.open(args.prescription)
        band = self.ds.read(1).astype(float)
        nod = self.ds.nodata
        self.mask = (np.isclose(band, nod) if nod is not None
                     else np.zeros_like(band, bool))
        valid = band[~self.mask]
        self.rate_min = float(valid.min())
        self.rate_max = float(valid.max())
        self.band = band
        self.to_raster = pyproj.Transformer.from_crs(
            "EPSG:4326", self.ds.crs, always_xy=True).transform
        self.bounds_wgs = rasterio.warp.transform_bounds(
            self.ds.crs, "EPSG:4326", *self.ds.bounds)

        with open(args.boundary) as f:
            gj = json.load(f)
        self.boundary = gj["features"][0]["geometry"]["coordinates"][0]

    # ------------------------------------------------------------ helpers

    def event(self, sysid, text):
        stamp = time.strftime("%H:%M:%S")
        self.log.append(f"[{stamp}] UAV{sysid} {text}")
        del self.log[:-40]
        print(f"[supervisor] UAV{sysid} {text}")

    def pwm_to_rate(self, pwm):
        a = self.args
        if pwm <= a.pwm_off + 50:
            return 0.0
        t = (pwm - a.pwm_min) / max(a.pwm_max - a.pwm_min, 1)
        return self.rate_min + max(min(t, 1.2), 0.0) * (self.rate_max - self.rate_min)

    def prescribed_at(self, lat, lon):
        x, y = self.to_raster(lon, lat)
        try:
            val = float(next(self.ds.sample([(x, y)]))[0])
        except Exception:
            return None
        if self.ds.nodata is not None and math.isclose(val, self.ds.nodata):
            return None
        return val if val > 0 else None

    def evaluate(self, d, prescribed):
        if d.lat is None:
            d.status = "no fix"
            return
        d.prescribed = prescribed
        if d.applied <= 0:
            d.status = "transit"
        elif d.prescribed is None:
            d.status = "deviation"
        else:
            err = abs(d.applied - d.prescribed) / d.prescribed
            d.status = "ok" if err <= self.args.tol else "deviation"
        if d.tank <= 0 and d.applied > 0:
            d.status = "empty"

    # ---------------------------------------------- MAVLink command senders
    # mavutil udpin replies to the last packet's source, so restore the
    # right vehicle's address before each send (multi-vehicle on one port).

    def _route(self, sysid):
        if sysid in self.addr:
            self.conn.last_address = self.addr[sysid]

    def send_mode(self, sysid, mode):
        self._route(sysid)
        self.conn.mav.command_long_send(
            sysid, 1, CMD_DO_SET_MODE, 0, 1, mode, 0, 0, 0, 0, 0)

    def send_arm(self, sysid):
        self._route(sysid)
        self.conn.mav.command_long_send(
            sysid, 1, CMD_ARM_DISARM, 0, 1, 0, 0, 0, 0, 0, 0)

    def send_takeoff(self, sysid, alt):
        self._route(sysid)
        self.conn.mav.command_long_send(
            sysid, 1, CMD_NAV_TAKEOFF, 0, 0, 0, 0, 0, 0, 0, alt)

    def send_set_current(self, sysid, seq):
        self._route(sysid)
        self.conn.mav.mission_set_current_send(sysid, 1, seq)

    def send_servo(self, sysid, pwm):
        self._route(sysid)
        self.conn.mav.command_long_send(
            sysid, 1, 183, 0, self.args.servo, pwm, 0, 0, 0, 0, 0)

    # ------------------------------------------------- supervisor state machine

    def supervise(self, sysid, d, now):
        a = self.args
        if a.no_supervise:
            return

        if d.phase == "normal":
            if not (d.armed and d.mode == MODE_AUTO):
                return
            reason = None
            if d.tank <= a.tank_rtl:
                reason = "tank"
            elif d.batt <= a.batt_rtl:
                reason = "batt"
            if reason:
                d.reason = reason
                d.resume_seq = max(d.mseq, 1)
                d.phase, d.sub_t = "rtl", 0.0
                self.send_servo(sysid, a.pwm_off)   # 關泵,避免返航沿途噴灑
                why = "藥量不足" if reason == "tank" else "電量不足"
                self.event(sysid, f"{why} (tank={d.tank:.2f}L batt={d.batt:.0f}%)"
                                  f" -> 關泵+RTL,記錄任務點 #{d.resume_seq}")

        elif d.phase == "rtl":
            if now - d.sub_t > 2.0:                    # (re)send until it sticks
                self.send_mode(sysid, MODE_RTL)
                self.send_servo(sysid, a.pwm_off)      # 連同關泵一起重送,防競態
                d.sub_t = now
            if not d.armed:                            # landed + disarmed
                d.phase = "servicing"
                d.service_end = now + a.service_time
                what = "加藥" if d.reason == "tank" else "換電池"
                self.event(sysid, f"已降落,{what}中 ({a.service_time:.0f}s)")

        elif d.phase == "servicing":
            if now >= d.service_end:
                d.tank = a.tank
                d.batt = 100.0
                d.phase, d.sub, d.sub_t = "resuming", "guided", 0.0
                self.event(sysid, f"補給完成,復飛續跑任務點 #{d.resume_seq}")

        elif d.phase == "resuming":
            retry = now - d.sub_t > 2.0
            if d.sub == "guided":
                if d.mode == MODE_GUIDED:
                    d.sub, d.sub_t = "arm", 0.0
                elif retry:
                    self.send_mode(sysid, MODE_GUIDED); d.sub_t = now
            elif d.sub == "arm":
                if d.armed:
                    d.sub, d.sub_t = "takeoff", 0.0
                elif retry:
                    self.send_arm(sysid); d.sub_t = now
            elif d.sub == "takeoff":
                if d.alt >= 0.8 * a.alt:
                    d.sub, d.sub_t = "setcur", 0.0
                elif retry:
                    self.send_takeoff(sysid, a.alt); d.sub_t = now
            elif d.sub == "setcur":
                if d.mseq == d.resume_seq:
                    d.sub, d.sub_t = "auto", 0.0
                elif retry:
                    self.send_set_current(sysid, d.resume_seq); d.sub_t = now
            elif d.sub == "auto":
                if d.mode == MODE_AUTO:
                    d.phase, d.sub, d.reason = "normal", "", ""
                    self.event(sysid, "已回到 AUTO,任務續行")
                elif retry:
                    self.send_mode(sysid, MODE_AUTO); d.sub_t = now

    # ------------------------------------------------------- receive loop

    def mavlink_loop(self):
        self.conn = mavutil.mavlink_connection(f"udpin:0.0.0.0:{self.args.port}")
        print(f"[mavlink] listening on udp:{self.args.port}")
        ft_s = max(self.args.flight_time * 60.0, 1.0)
        while True:
            try:
                msg = self.conn.recv_match(blocking=True, timeout=0.5)
                now = time.time()

                if msg is None:                        # periodic supervisor tick
                    with self.lock:
                        for sysid, d in self.drones.items():
                            self.supervise(sysid, d, now)
                    continue

                sysid = msg.get_srcSystem()
                if sysid == 0:
                    continue
                self.addr[sysid] = self.conn.last_address
                t = msg.get_type()

                if t == "HEARTBEAT":
                    if msg.type not in (1, 2, 13, 14):  # only actual vehicles
                        continue
                    if sysid not in self._requested:
                        self._requested.add(sysid)
                        for mid in (MSG_GLOBAL_POSITION_INT,
                                    MSG_SERVO_OUTPUT_RAW, MSG_MISSION_CURRENT):
                            self.conn.mav.command_long_send(
                                sysid, 1, CMD_SET_MESSAGE_INTERVAL, 0,
                                mid, 200000, 0, 0, 0, 0, 0)   # 5 Hz
                        print(f"[mavlink] vehicle SYSID={sysid} online")
                    with self.lock:
                        d = self.drones.setdefault(sysid, DroneState(self.args.tank))
                        d.mode = msg.custom_mode
                        d.armed = bool(msg.base_mode & ARMED_BIT)
                        d.last_seen = now
                        self.supervise(sysid, d, now)

                elif t == "GLOBAL_POSITION_INT":
                    lat, lon = msg.lat / 1e7, msg.lon / 1e7
                    prescribed = self.prescribed_at(lat, lon)   # sample outside lock
                    with self.lock:
                        d = self.drones.setdefault(sysid, DroneState(self.args.tank))
                        if d.home_lat is None:
                            d.home_lat, d.home_lon = lat, lon   # launch point
                        if d.last_t is not None:
                            dt = min(now - d.last_t, 2.0)
                            if d.applied > 0 and d.tank > 0:
                                flow = (d.applied * self.args.spray_width
                                        * d.gs / 10000.0)       # L/s
                                d.tank = max(0.0, d.tank - flow * dt)
                            if d.armed:
                                d.batt = max(0.0, d.batt - dt * 100.0 / ft_s)
                        d.last_t = now
                        d.lat, d.lon = lat, lon
                        d.alt = msg.relative_alt / 1000.0
                        d.gs = math.hypot(msg.vx, msg.vy) / 100.0
                        d.hdg = msg.hdg / 100.0 if msg.hdg != 65535 else 0.0
                        d.last_seen = now
                        self.evaluate(d, prescribed)
                        self.supervise(sysid, d, now)

                elif t == "SERVO_OUTPUT_RAW":
                    pwm = int(getattr(msg, f"servo{self.args.servo}_raw", 0) or 0)
                    with self.lock:
                        d = self.drones.setdefault(sysid, DroneState(self.args.tank))
                        d.pwm = pwm
                        d.applied = round(self.pwm_to_rate(pwm), 2)
                        d.last_seen = now
                        self.evaluate(d, d.prescribed)

                elif t == "MISSION_CURRENT":
                    with self.lock:
                        d = self.drones.setdefault(sysid, DroneState(self.args.tank))
                        d.mseq = msg.seq
            except Exception:
                import traceback
                traceback.print_exc()
                time.sleep(0.2)

    # ------------------------------------------------------------ payloads

    def grid_payload(self):
        vals = np.where(self.mask, None, np.round(self.band, 2))
        return {
            "bounds": list(self.bounds_wgs),
            "values": vals.tolist(),
            "rate_min": self.rate_min,
            "rate_max": self.rate_max,
            "boundary": self.boundary,
            "tol": self.args.tol,
        }

    def state_payload(self):
        now = time.time()
        out = {}
        with self.lock:
            for sysid, d in self.drones.items():
                out[str(sysid)] = {
                    "lat": d.lat, "lon": d.lon, "alt": round(d.alt, 1),
                    "hdg": round(d.hdg, 1), "gs": round(d.gs, 1),
                    "pwm": d.pwm, "applied": d.applied,
                    "prescribed": d.prescribed, "status": d.status,
                    "tank": round(d.tank, 2),
                    "tank_pct": round(100 * d.tank / self.args.tank, 1)
                        if self.args.tank > 0 else 0,
                    "batt": round(d.batt, 1),
                    "phase": d.phase, "reason": d.reason, "mseq": d.mseq,
                    "stale": now - d.last_seen > 3,
                }
            log = list(self.log)
        return {"t": now, "drones": out, "log": log}


# ------------------------------------------------------------------- web

PAGE = """<!doctype html>
<html lang="zh-Hant"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>VRA Monitor</title>
<style>
:root{
  --bg:#16180F; --panel:#1E2214; --line:#343B22;
  --ink:#E8EBDD; --dim:#9AA37F;
  --ok:#8FD14F; --warn:#FF5D3A; --transit:#6D7A8C; --svc:#D9A73B;
}
*{box-sizing:border-box;margin:0}
body{background:var(--bg);color:var(--ink);
  font:14px/1.4 system-ui,"Noto Sans TC",sans-serif;display:flex;height:100vh}
#mapwrap{flex:1;position:relative}
canvas{position:absolute;inset:0;width:100%;height:100%}
#side{width:300px;background:var(--panel);border-left:1px solid var(--line);
  padding:14px;overflow-y:auto;display:flex;flex-direction:column}
h1{font-size:13px;letter-spacing:.18em;color:var(--dim);
  text-transform:uppercase;margin-bottom:10px}
.card{border:1px solid var(--line);border-radius:6px;padding:10px;margin-bottom:12px}
.card.dev{border-color:var(--warn)}
.card.svc{border-color:var(--svc)}
.head{display:flex;justify-content:space-between;align-items:center;margin-bottom:8px}
.sysid{font-weight:700;font-size:15px}
.badge{font-size:11px;padding:2px 8px;border-radius:10px;font-weight:600;margin-left:4px}
.b-ok{background:var(--ok);color:#101400}
.b-deviation{background:var(--warn);color:#fff}
.b-transit{background:var(--transit);color:#fff}
.b-empty{background:#B0261B;color:#fff}
.b-nofix,.b-stale{background:#3A3F2C;color:var(--dim)}
.b-rtl,.b-servicing,.b-resuming{background:var(--svc);color:#171102}
.num{font-family:ui-monospace,Menlo,monospace}
.row{display:flex;justify-content:space-between;font-size:12.5px;
  color:var(--dim);margin:2px 0}
.row .num{color:var(--ink)}
.bars{margin-top:8px}
.blabel{font-size:10.5px;color:var(--dim);display:flex;
  justify-content:space-between;margin:4px 0 2px}
.track{height:9px;background:#0F110A;border-radius:4px;overflow:hidden}
.fill{height:100%;border-radius:4px;transition:width .3s}
#legend{position:absolute;left:12px;bottom:12px;background:rgba(22,24,15,.85);
  border:1px solid var(--line);border-radius:6px;padding:8px 10px;font-size:11px}
#lgrad{width:170px;height:9px;border-radius:4px;margin:4px 0}
.lrow{display:flex;justify-content:space-between;color:var(--dim)}
#empty{color:var(--dim);font-size:12.5px}
#log{margin-top:auto;border-top:1px solid var(--line);padding-top:8px;
  font-size:11px;color:var(--dim);max-height:150px;overflow-y:auto;
  font-family:ui-monospace,Menlo,monospace;line-height:1.5}
</style></head><body>
<div id="mapwrap"><canvas id="cv"></canvas>
  <div id="legend">處方噴量 L/ha(綠=NDVI高·少噴,紅=NDVI低·多噴)
    <div id="lgrad"></div>
    <div class="lrow"><span id="lmin"></span><span id="lmax"></span></div></div>
</div>
<div id="side"><h1>VRA Live Monitor</h1><div id="cards">
  <div id="empty">等待 MAVLink 心跳…</div></div>
  <div id="log"></div></div>
<script>
const cv=document.getElementById('cv'),ctx=cv.getContext('2d');
let grid=null,drones={},trails={},logLines=[];
const cmap=t=>{ // NDVI 慣例:綠=NDVI高=低噴量,紅=NDVI低=高噴量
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
function draw(){
  cv.width=cv.clientWidth*devicePixelRatio;cv.height=cv.clientHeight*devicePixelRatio;
  ctx.fillStyle='#16180F';ctx.fillRect(0,0,cv.width,cv.height);
  if(!grid)return;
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
  for(const id in trails)trails[id].forEach(pt=>{
    const[x,y]=p(pt[1],pt[0]);
    ctx.fillStyle=pt[2]<=0?'#6D7A8C':cmap((pt[2]-grid.rate_min)/(grid.rate_max-grid.rate_min||1));
    ctx.beginPath();ctx.arc(x,y,2.6*devicePixelRatio,0,7);ctx.fill();
    if(pt[3]){ctx.strokeStyle='#FF5D3A';ctx.lineWidth=1.4*devicePixelRatio;ctx.stroke()}});
  for(const id in drones){const d=drones[id];if(d.lat==null)continue;
    const[x,y]=p(d.lon,d.lat),a=(d.hdg-90)*Math.PI/180,R=9*devicePixelRatio;
    ctx.save();ctx.translate(x,y);ctx.rotate(a);
    ctx.fillStyle=(d.status==='deviation'||d.status==='empty')?'#FF5D3A':
      (d.phase!=='normal'?'#D9A73B':'#E8EBDD');
    ctx.beginPath();ctx.moveTo(R,0);ctx.lineTo(-R*0.7,R*0.6);
    ctx.lineTo(-R*0.7,-R*0.6);ctx.closePath();ctx.fill();ctx.restore();
    ctx.fillStyle='#E8EBDD';
    ctx.font=`${11*devicePixelRatio}px ui-monospace`;
    ctx.fillText('#'+id,x+R+3,y-R)}}
function bfill(pct,low){return `<div class="track"><div class="fill"
  style="width:${pct}%;background:${pct<low?'var(--warn)':'#4FA3D1'}"></div></div>`}
function card(id,d){
  const g=grid||{rate_min:0,rate_max:1};
  const pc=d.prescribed==null?0:(d.prescribed-g.rate_min)/(g.rate_max-g.rate_min||1);
  const ac=d.applied<=0?0:(d.applied-g.rate_min)/(g.rate_max-g.rate_min||1);
  const st=d.stale?'stale':d.status.replace(' ','');
  const sn={ok:'合規',deviation:'偏差',transit:'轉場',nofix:'無定位',stale:'失聯',empty:'藥盡'};
  const pn={rtl:'返航補給',servicing:d.reason==='tank'?'加藥中':'換電中',resuming:'復飛中'};
  const svc=d.phase!=='normal';
  return `<div class="card ${st==='deviation'?'dev':''} ${svc?'svc':''}">
  <div class="head"><span class="sysid">UAV #${id}
    <span class="num" style="font-size:11px;color:var(--dim)">WP#${d.mseq}</span></span>
    <span>${svc?`<span class="badge b-${d.phase}">${pn[d.phase]}</span>`:''}
    <span class="badge b-${st}">${sn[st]||st}</span></span></div>
  <div class="row"><span>位置</span><span class="num">${d.lat==null?'--':d.lat.toFixed(5)+', '+d.lon.toFixed(5)}</span></div>
  <div class="row"><span>高度 / 地速</span><span class="num">${d.alt} m · ${d.gs} m/s</span></div>
  <div class="row"><span>泵 PWM</span><span class="num">${d.pwm}</span></div>
  <div class="bars">
    <div class="blabel"><span>處方</span><span class="num">${d.prescribed==null?'—':d.prescribed.toFixed(1)+' L/ha'}</span></div>
    <div class="track"><div class="fill" style="width:${(pc*100).toFixed(0)}%;background:#9AA37F"></div></div>
    <div class="blabel"><span>實噴</span><span class="num">${d.applied<=0?'關':d.applied.toFixed(1)+' L/ha'}</span></div>
    <div class="track"><div class="fill" style="width:${(ac*100).toFixed(0)}%;
      background:${st==='deviation'||st==='empty'?'var(--warn)':'var(--ok)'}"></div></div>
    <div class="blabel"><span>藥箱</span><span class="num">${d.tank.toFixed(2)} L (${d.tank_pct.toFixed(0)}%)</span></div>
    ${bfill(d.tank_pct,15)}
    <div class="blabel"><span>電量</span><span class="num">${d.batt.toFixed(0)}%</span></div>
    ${bfill(d.batt,25)}
  </div></div>`}
async function tick(){
  try{const r=await fetch('/state'),j=await r.json();drones=j.drones;logLines=j.log;
    for(const id in drones){const d=drones[id];if(d.lat==null)continue;
      const tr=trails[id]=trails[id]||[];const last=tr[tr.length-1];
      if(!last||Math.abs(last[0]-d.lat)>3e-6||Math.abs(last[1]-d.lon)>3e-6)
        tr.push([d.lat,d.lon,d.applied,d.status==='deviation']);
      if(tr.length>6000)tr.shift()}
    const ids=Object.keys(drones);
    document.getElementById('cards').innerHTML=
      ids.length?ids.map(id=>card(id,drones[id])).join(''):
      '<div id="empty">等待 MAVLink 心跳…</div>';
    const lg=document.getElementById('log');
    lg.innerHTML=logLines.slice().reverse().join('<br>');
    draw()}catch(e){}}
async function init(){
  grid=await(await fetch('/grid')).json();
  const lg=document.getElementById('lgrad');
  lg.style.background=`linear-gradient(90deg,${[0,.25,.5,.75,1].map(cmap).join(',')})`;
  document.getElementById('lmin').textContent=grid.rate_min.toFixed(0);
  document.getElementById('lmax').textContent=grid.rate_max.toFixed(0);
  draw();setInterval(tick,500)}
addEventListener('resize',draw);init();
</script></body></html>"""


def main():
    ap = argparse.ArgumentParser(
        description="VRA real-time compliance monitor + fleet supervisor")
    ap.add_argument("--prescription", required=True)
    ap.add_argument("--boundary", required=True)
    ap.add_argument("--port", type=int, default=14552, help="MAVLink UDP in")
    ap.add_argument("--http", type=int, default=5000)
    ap.add_argument("--servo", type=int, default=9)
    ap.add_argument("--pwm-off", type=int, default=1000)
    ap.add_argument("--pwm-min", type=int, default=1200)
    ap.add_argument("--pwm-max", type=int, default=1900)
    ap.add_argument("--tol", type=float, default=0.15,
                    help="allowed relative deviation, e.g. 0.15 = 15%%")
    ap.add_argument("--spray-width", type=float, default=5.0,
                    help="effective swath width, m (consumption calc)")
    ap.add_argument("--tank", type=float, default=15.0,
                    help="tank capacity per drone, L")
    ap.add_argument("--tank-rtl", type=float, default=0.5,
                    help="return for refill when tank falls to this, L")
    ap.add_argument("--flight-time", type=float, default=15.0,
                    help="simulated full-battery flight time, minutes")
    ap.add_argument("--batt-rtl", type=float, default=25.0,
                    help="return for battery swap at this %%")
    ap.add_argument("--service-time", type=float, default=10.0,
                    help="simulated refill / battery swap duration, s")
    ap.add_argument("--alt", type=float, default=3.0,
                    help="resume takeoff altitude, m")
    ap.add_argument("--no-supervise", action="store_true",
                    help="monitor only, never command the vehicles")
    args = ap.parse_args()

    mon = Monitor(args)
    threading.Thread(target=mon.mavlink_loop, daemon=True).start()

    app = Flask(__name__)

    @app.get("/")
    def index():
        return Response(PAGE, mimetype="text/html")

    @app.get("/grid")
    def grid():
        return jsonify(mon.grid_payload())

    @app.get("/state")
    def state():
        return jsonify(mon.state_payload())

    print(f"[web] dashboard on http://127.0.0.1:{args.http}"
          f"  (supervisor {'OFF' if args.no_supervise else 'ON'})")
    app.run(host="0.0.0.0", port=args.http, threaded=True)


if __name__ == "__main__":
    main()
