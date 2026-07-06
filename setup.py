"""
setup.py — Membuat seluruh proyek Seed Filler 3D secara otomatis.
Jalankan: python setup.py
"""
import os

BASE = "seed-filler-3d"

# ============================================================
# FUNGSI HELPER
# ============================================================
def w(path, content):
    """Tulis file, buat folder otomatis."""
    full = os.path.join(BASE, path)
    os.makedirs(os.path.dirname(full), exist_ok=True)
    with open(full, "w", encoding="utf-8") as f:
        f.write(content)
    print(f"  OK  {path}")

# ============================================================
# MULAI
# ============================================================
print(f"\n{'='*50}")
print(f"  Membuat proyek: {BASE}/")
print(f"{'='*50}\n")

# ============================================================
# 1. backend/requirements.txt
# ============================================================
w("backend/requirements.txt", """fastapi==0.104.1
uvicorn==0.24.0
websockets==12.0
numpy==1.26.2
requests==2.31.0
""")

# ============================================================
# 2. backend/config.py
# ============================================================
w("backend/config.py", """import math

WHEEL_RADIUS = 0.032465
GEAR_RATIO = 1.0
WHEELBASE = 0.2365
BODY_LEN = 0.38415
BODY_WID = 0.09622
WHEEL_LEN = 0.06493
WHEEL_WID = 0.033
BODY_HEIGHT = 0.04

AREA_W = 10.0
AREA_H = 6.0

V_BASE = 0.8
DT = 0.05
LOOKAHEAD = 0.8
MAX_STEER_DEG = 60.0
MAX_STEER_RATE = math.radians(60.0)
SERVO_CENTER = 75
SERVO_LEFT_LIMIT = 55
SERVO_RIGHT_LIMIT = 110
MOTOR_PWM_MAX = 180

INVERT_MOTOR = True
INVERT_STEER = True

ROBOT_IP = "http://192.168.4.1"
HTTP_TIMEOUT = 0.15

PLANT_SPACING = 0.8
MIN_STRAIGHT_LEN = 1.2
CORNER_AVOID_DIST = 0.6
STEPPER_MAX_STEPS = 400
STEPPER_DOWN_TIME = 0.5
STEPPER_UP_TIME = 0.4
STEPPER_HOLD_TIME = 0.15
STEPPER_WAIT_TIME = 0.2

MODE_IDLE = "IDLE"
MODE_SIM = "SIM"
MODE_HW = "HW"
MODE_CEILING = "CEILING"

SF_MOVING = "MOVING"
SF_APPROACHING = "APPROACHING"
SF_STOPPING = "STOPPING"
SF_STEPPER_DOWN = "STEPPER_DOWN"
SF_HOLDING = "HOLDING"
SF_STEPPER_UP = "STEPPER_UP"
SF_WAITING = "WAITING"
SF_DONE = "DONE"
SF_IDLE = "IDLE"

HISTORY_LEN = 100
MAX_TRAJ_POINTS = 5000

SERVER_HOST = "0.0.0.0"
SERVER_PORT = 8000
""")

# ============================================================
# 3. backend/controller.py
# ============================================================
w("backend/controller.py", """import math
import numpy as np
from config import *


def generate_path():
    pts = []
    rows_y = [0.5, 1.5, 2.5, 3.5, 4.5, 5.5]
    for i, y in enumerate(rows_y):
        if i % 2 == 0:
            pts.append((0.5, y)); pts.append((9.5, y))
        else:
            pts.append((9.5, y)); pts.append((0.5, y))
    return np.array(pts, dtype=float)


def calculate_turn_angles(path):
    n = len(path)
    angles = []
    for i in range(n - 1):
        dx = path[i+1][0] - path[i][0]
        dy = path[i+1][1] - path[i][1]
        angles.append(math.atan2(dy, dx))
    turn_angles = [0.0]
    for i in range(1, len(angles)):
        diff = angles[i] - angles[i-1]
        while diff > math.pi: diff -= 2*math.pi
        while diff < -math.pi: diff += 2*math.pi
        turn_angles.append(abs(diff))
    turn_angles.append(0.0)
    return turn_angles


def generate_plant_points(path):
    turn_angles = calculate_turn_angles(path)
    plant_pts = []
    n = len(path)
    for i in range(n - 1):
        x1, y1 = path[i]; x2, y2 = path[i+1]
        seg_len = math.hypot(x2-x1, y2-y1)
        if seg_len < MIN_STRAIGHT_LEN:
            continue
        dx, dy = x2-x1, y2-y1
        margin = CORNER_AVOID_DIST
        if margin * 2 >= seg_len:
            continue
        effective_len = seg_len - margin * 2
        num_plants = int(effective_len / PLANT_SPACING)
        if num_plants <= 0:
            continue
        for j in range(num_plants):
            t = (margin + (j + 0.5) * PLANT_SPACING) / seg_len
            plant_pts.append((x1 + t*dx, y1 + t*dy))
    return plant_pts


def find_lookahead(path, pos, lookahead, start_seg, heading, max_seg_look=10):
    px, py = pos
    hx, hy = heading
    n = len(path)
    candidates = []
    end_seg = min(n - 1, start_seg + max_seg_look)
    if start_seg >= n - 1:
        return np.array(path[-1]), n - 2
    for i in range(start_seg, end_seg):
        x1, y1 = path[i]; x2, y2 = path[i+1]
        dx, dy = x2-x1, y2-y1
        a = dx*dx + dy*dy
        if a < 1e-12: continue
        b = 2*(dx*(x1-px) + dy*(y1-py))
        c = (x1-px)**2 + (y1-py)**2 - lookahead**2
        disc = b*b - 4*a*c
        if disc < 0: continue
        sq = math.sqrt(disc)
        for t in [(-b-sq)/(2*a), (-b+sq)/(2*a)]:
            if 0.0 <= t <= 1.0:
                lx, ly = x1+t*dx, y1+t*dy
                if (lx-px)*hx + (ly-py)*hy > 1e-9:
                    candidates.append((i, t, np.array([lx, ly])))
    if candidates:
        i_best, t_best, p_best = min(candidates, key=lambda k: (k[0], k[1]))
        return p_best, i_best
    try:
        if start_seg < n-1:
            x1, y1 = path[start_seg]; x2, y2 = path[start_seg+1]
            dx, dy = x2-x1, y2-y1
            s2 = dx*dx + dy*dy
            if s2 < 1e-12:
                return find_lookahead(path, pos, lookahead, start_seg+1, heading, max_seg_look)
            sl = math.sqrt(s2)
            t0 = ((px-x1)*dx + (py-y1)*dy) / s2
            t_tar = min(1.0, max(0.0, t0) + lookahead/sl)
            vx, vy = x1+t_tar*dx, y1+t_tar*dy
            if (vx-px)*hx + (vy-py)*hy <= 0:
                t_tar = min(1.0, t_tar + 0.001)
                vx, vy = x1+t_tar*dx, y1+t_tar*dy
            return np.array([vx, vy]), start_seg
    except:
        pass
    return np.array(path[-1]), n-2


def pure_pursuit(path, rear_pos, yaw, lookahead, wheelbase, max_steer_rad, start_seg):
    try:
        heading = (math.cos(yaw), math.sin(yaw))
        look_pt, seg_idx = find_lookahead(path, rear_pos, lookahead, start_seg, heading)
        dx = look_pt[0] - rear_pos[0]
        dy = look_pt[1] - rear_pos[1]
        xf = math.cos(yaw)*dx + math.sin(yaw)*dy
        yl = -math.sin(yaw)*dx + math.cos(yaw)*dy
        if not (math.isfinite(xf) and math.isfinite(yl)):
            return 0.0, look_pt, seg_idx
        if xf <= 0.0:
            look_pt, seg_idx = find_lookahead(path, rear_pos, lookahead, min(start_seg+1, len(path)-2), heading)
            dx = look_pt[0]-rear_pos[0]; dy = look_pt[1]-rear_pos[1]
            xf = math.cos(yaw)*dx + math.sin(yaw)*dy
            yl = -math.sin(yaw)*dx + math.cos(yaw)*dy
        if abs(xf) < 1e-9 and abs(yl) < 1e-9:
            return 0.0, look_pt, seg_idx
        curvature = 2.0 * yl / (lookahead**2)
        steer = math.atan(curvature * wheelbase)
        steer = max(-max_steer_rad, min(max_steer_rad, steer))
        return steer, look_pt, seg_idx
    except:
        return 0.0, np.array([rear_pos[0], rear_pos[1]]), start_seg


def map_steering_to_servo(steer_rad, max_steer_rad):
    n = steer_rad / max_steer_rad if max_steer_rad != 0 else 0
    if INVERT_STEER: n = -n
    if n < 0:
        a = SERVO_CENTER + (n * (SERVO_CENTER - SERVO_LEFT_LIMIT))
    else:
        a = SERVO_CENTER + (n * (SERVO_RIGHT_LIMIT - SERVO_CENTER))
    return int(max(SERVO_LEFT_LIMIT, min(SERVO_RIGHT_LIMIT, a)))


class RobotController:
    def __init__(self):
        self.reset()

    def reset(self):
        self.rear_x = 0.5; self.rear_y = 0.5; self.yaw = 0.0
        self.v_linear = 0.0; self.w_angular = 0.0
        self.steer = 0.0; self.prev_steer = 0.0
        self.servo_deg = SERVO_CENTER
        self.motor_pwm = 0; self.motor_dir = 0
        self.mode = MODE_IDLE; self.is_running = False
        self.path_done = False; self.robot_online = False
        self.trajectory = [(0.5, 0.5)]
        self.history_v = [0]*HISTORY_LEN
        self.history_w = [0]*HISTORY_LEN
        self.history_servo = [0]*HISTORY_LEN
        self.history_stepper = [0]*HISTORY_LEN
        self.vision_detected = False; self.vision_confidence = 0.0
        self.vision_x = None; self.vision_y = None; self.vision_yaw = None
        self.record_session = False; self.session_data = []

        self.sf_state = SF_IDLE
        self.sf_plant_idx = 0; self.sf_planted = []
        self.sf_plant_count = 0; self.sf_total = 0
        self.sf_stepper_pos = 0.0; self.sf_stepper_timer = 0.0
        self.sf_stop_timer = 0.0; self.sf_current_seg = 0
        self.sf_last_look = None; self.sf_target = None

        self.path = generate_path()
        self.plant_points = generate_plant_points(self.path)
        self.sf_total = len(self.plant_points)

    def _update_filler(self):
        s = self.sf_state
        max_steer = math.radians(MAX_STEER_DEG)

        if self.sf_plant_idx >= self.sf_total:
            self.sf_state = SF_DONE; self.path_done = True; self.is_running = False
            return 0.0, 0.0, False

        tx, ty = self.plant_points[self.sf_plant_idx]
        dist = math.hypot(tx - self.rear_x, ty - self.rear_y)
        self.sf_target = [tx, ty]

        if s == SF_MOVING:
            if dist < 0.6:
                self.sf_state = SF_APPROACHING
            desired, lp, seg = pure_pursuit(self.path, (self.rear_x, self.rear_y), self.yaw, LOOKAHEAD, WHEELBASE, max_steer, self.sf_current_seg)
            self.sf_current_seg = max(self.sf_current_seg, seg)
            self.sf_last_look = [float(lp[0]), float(lp[1])]
            return V_BASE, desired, True

        elif s == SF_APPROACHING:
            desired, lp, seg = pure_pursuit(self.path, (self.rear_x, self.rear_y), self.yaw, LOOKAHEAD, WHEELBASE, max_steer, self.sf_current_seg)
            self.sf_current_seg = max(self.sf_current_seg, seg)
            self.sf_last_look = [float(lp[0]), float(lp[1])]
            v_slow = V_BASE * max(0.2, dist / 0.6)
            if dist < 0.12:
                self.sf_state = SF_STOPPING; self.sf_stop_timer = 0
                return 0.0, 0.0, True
            return v_slow, desired, True

        elif s == SF_STOPPING:
            self.sf_stop_timer += DT
            if self.sf_stop_timer > 0.2:
                self.sf_state = SF_STEPPER_DOWN; self.sf_stepper_timer = 0
            return 0.0, 0.0, True

        elif s == SF_STEPPER_DOWN:
            self.sf_stepper_timer += DT
            self.sf_stepper_pos = min(1.0, self.sf_stepper_timer / STEPPER_DOWN_TIME)
            if self.sf_stepper_timer >= STEPPER_DOWN_TIME:
                self.sf_stepper_pos = 1.0; self.sf_state = SF_HOLDING; self.sf_stepper_timer = 0
            return 0.0, 0.0, True

        elif s == SF_HOLDING:
            self.sf_stepper_timer += DT
            if self.sf_stepper_timer >= STEPPER_HOLD_TIME:
                self.sf_state = SF_STEPPER_UP; self.sf_stepper_timer = 0
            return 0.0, 0.0, True

        elif s == SF_STEPPER_UP:
            self.sf_stepper_timer += DT
            self.sf_stepper_pos = max(0.0, 1.0 - self.sf_stepper_timer / STEPPER_UP_TIME)
            if self.sf_stepper_timer >= STEPPER_UP_TIME:
                self.sf_stepper_pos = 0.0; self.sf_state = SF_WAITING; self.sf_stepper_timer = 0
            return 0.0, 0.0, True

        elif s == SF_WAITING:
            self.sf_stepper_timer += DT
            if self.sf_stepper_timer >= STEPPER_WAIT_TIME:
                self.sf_planted.append((tx, ty))
                self.sf_plant_count = len(self.sf_planted)
                self.sf_plant_idx += 1
                self.sf_state = SF_MOVING
            return 0.0, 0.0, True

        return 0.0, 0.0, False

    def tick(self):
        if not self.is_running or self.path_done:
            return

        max_steer = math.radians(MAX_STEER_DEG)
        v_cmd, steer_cmd, motor_on = self._update_filler()

        max_ds = MAX_STEER_RATE * DT
        ds = steer_cmd - self.prev_steer
        if ds > max_ds: steer_cmd = self.prev_steer + max_ds
        elif ds < -max_ds: steer_cmd = self.prev_steer - max_ds
        self.prev_steer = steer_cmd
        self.steer = steer_cmd

        self.servo_deg = map_steering_to_servo(steer_cmd, max_steer)
        sf = max(0.3, 1.0 - (abs(steer_cmd)/max_steer)*0.6) if max_steer != 0 else 1.0
        self.motor_pwm = int(MOTOR_PWM_MAX * sf * (v_cmd/V_BASE)) if V_BASE != 0 else 0
        self.motor_dir = 0 if INVERT_MOTOR else 1

        if self.mode == MODE_SIM and motor_on and v_cmd > 0.01:
            omega = (v_cmd / WHEELBASE) * math.tan(steer_cmd) if WHEELBASE != 0 else 0
            if math.isfinite(omega):
                self.rear_x += v_cmd * math.cos(self.yaw) * DT
                self.rear_y += v_cmd * math.sin(self.yaw) * DT
                self.yaw += omega * DT

        self.v_linear = v_cmd if self.mode == MODE_SIM else 0
        self.w_angular = (v_cmd / WHEELBASE) * math.tan(steer_cmd) if (WHEELBASE != 0 and self.mode == MODE_SIM) else 0

        self.history_v.append(self.v_linear)
        self.history_w.append(self.w_angular)
        self.history_servo.append(self.servo_deg - SERVO_CENTER)
        self.history_stepper.append(self.sf_stepper_pos)
        if len(self.history_v) > HISTORY_LEN:
            self.history_v = self.history_v[-HISTORY_LEN:]
            self.history_w = self.history_w[-HISTORY_LEN:]
            self.history_servo = self.history_servo[-HISTORY_LEN:]
            self.history_stepper = self.history_stepper[-HISTORY_LEN:]

        self.trajectory.append((self.rear_x, self.rear_y))
        if len(self.trajectory) > MAX_TRAJ_POINTS:
            self.trajectory = self.trajectory[-MAX_TRAJ_POINTS:]

        if self.record_session:
            self.session_data.append([self.v_linear, self.w_angular, self.servo_deg - SERVO_CENTER, self.sf_stepper_pos, self.sf_state])

    def get_state(self):
        return {
            "rear_x": self.rear_x, "rear_y": self.rear_y, "yaw": self.yaw,
            "v_linear": self.v_linear, "w_angular": self.w_angular,
            "steer": self.steer, "servo_deg": self.servo_deg,
            "motor_pwm": self.motor_pwm, "motor_dir": self.motor_dir,
            "mode": self.mode, "is_running": self.is_running,
            "robot_online": self.robot_online, "path_done": self.path_done,
            "trajectory": self.trajectory[-400:],
            "history_v": list(self.history_v), "history_w": list(self.history_w),
            "history_servo": list(self.history_servo), "history_stepper": list(self.history_stepper),
            "vision_detected": self.vision_detected, "vision_confidence": self.vision_confidence,
            "vision_x": self.vision_x, "vision_y": self.vision_y, "vision_yaw": self.vision_yaw,
            "sf_state": self.sf_state,
            "sf_plant_count": self.sf_plant_count, "sf_total": self.sf_total,
            "sf_stepper_pos": self.sf_stepper_pos, "sf_stepper_timer": self.sf_stepper_timer,
            "sf_stop_timer": self.sf_stop_timer, "sf_current_seg": self.sf_current_seg,
            "sf_planted": self.sf_planted[-300:],
            "sf_target": self.sf_target,
            "sf_last_look": self.sf_last_look,
        }
""")

# ============================================================
# 4. backend/app.py
# ============================================================
w("backend/app.py", """import asyncio
import json
import csv
import datetime
from typing import List
from fastapi import FastAPI, WebSocket, WebSocketDisconnect
from fastapi.middleware.cors import CORSMiddleware
from config import *
from controller import RobotController

app = FastAPI(title="Seed Filler 3D")
app.add_middleware(CORSMiddleware, allow_origins=["*"], allow_methods=["*"], allow_headers=["*"])

ctrl = RobotController()

class Manager:
    def __init__(self):
        self.clients: List[WebSocket] = []
    async def connect(self, ws):
        await ws.accept(); self.clients.append(ws)
    def disconnect(self, ws):
        if ws in self.clients: self.clients.remove(ws)
    async def broadcast(self, msg):
        dead = []
        for ws in self.clients:
            try: await ws.send_json(msg)
            except: dead.append(ws)
        for ws in dead: self.disconnect(ws)

mgr = Manager()
running = False

async def loop():
    global running
    while running:
        ctrl.tick()
        state = ctrl.get_state()
        state["type"] = "state"
        state["path"] = ctrl.path.tolist()
        state["plant_points"] = ctrl.plant_points
        await mgr.broadcast(state)
        await asyncio.sleep(DT)

@app.on_event("startup")
async def on_start():
    global running
    running = True
    asyncio.create_task(loop())
    print(f"\\n{'='*45}")
    print(f"  SEED FILLER 3D BACKEND")
    print(f"  http://{SERVER_HOST}:{SERVER_PORT}")
    print(f"  Plant Points: {ctrl.sf_total}")
    print(f"{'='*45}\\n")

@app.on_event("shutdown")
async def on_stop():
    global running
    running = False

@app.get("/api/status")
async def status():
    s = ctrl.get_state()
    s["path"] = ctrl.path.tolist()
    s["plant_points"] = ctrl.plant_points
    return s

@app.websocket("/ws")
async def ws_endpoint(ws: WebSocket):
    await mgr.connect(ws)
    try:
        while True:
            data = await ws.receive_json()
            cmd = data.get("cmd", "")
            if cmd == "start_sim":
                ctrl.is_running = True; ctrl.mode = MODE_SIM
                if ctrl.sf_state == SF_IDLE: ctrl.sf_state = SF_MOVING
            elif cmd == "stop":
                ctrl.is_running = False; ctrl.mode = MODE_IDLE; ctrl.sf_state = SF_IDLE
                if ctrl.record_session: _save()
            elif cmd == "reset":
                was_recording = ctrl.record_session
                ctrl.reset()
                ctrl.record_session = was_recording
            elif cmd == "toggle_log":
                ctrl.record_session = not ctrl.record_session
                if ctrl.record_session: ctrl.session_data = []
    except WebSocketDisconnect:
        mgr.disconnect(ws)
    except Exception as e:
        print(f"WS Error: {e}")
        mgr.disconnect(ws)

def _save():
    if not ctrl.session_data: return
    ts = datetime.datetime.now().strftime('%Y%m%d_%H%M%S')
    fn = f"filler_{ts}.csv"
    try:
        with open(fn, 'w', newline='') as f:
            wr = csv.writer(f)
            wr.writerow(["Step","Vel","AngVel","Steer","Stepper","State"])
            for i, r in enumerate(ctrl.session_data): wr.writerow([i]+r)
        print(f"Saved: {fn}")
    except Exception as e: print(f"Save error: {e}")
    ctrl.record_session = False

if __name__ == "__main__":
    import uvicorn
    uvicorn.run(app, host=SERVER_HOST, port=SERVER_PORT)
""")

# ============================================================
# 5. frontend/package.json
# ============================================================
w("frontend/package.json", """{
  "name": "seed-filler-3d",
  "private": true,
  "version": "1.0.0",
  "type": "module",
  "scripts": {
    "dev": "vite",
    "build": "vite build",
    "preview": "vite preview"
  },
  "dependencies": {
    "react": "^18.2.0",
    "react-dom": "^18.2.0",
    "@react-three/fiber": "^8.15.12",
    "@react-three/drei": "^9.92.7",
    "three": "^0.160.1",
    "chart.js": "^4.4.1",
    "react-chartjs-2": "^5.2.0"
  },
  "devDependencies": {
    "@types/react": "^18.2.43",
    "@types/react-dom": "^18.2.17",
    "@vitejs/plugin-react": "^4.2.1",
    "vite": "^5.0.8"
  }
}
""")

# ============================================================
# 6. frontend/vite.config.js
# ============================================================
w("frontend/vite.config.js", """import { defineConfig } from 'vite'
import react from '@vitejs/plugin-react'

export default defineConfig({
  plugins: [react()],
  server: {
    proxy: {
      '/ws': { target: 'ws://localhost:8000', ws: true },
      '/api': { target: 'http://localhost:8000' }
    }
  }
})
""")

# ============================================================
# 7. frontend/index.html
# ============================================================
w("frontend/index.html", """<!DOCTYPE html>
<html lang="id">
<head>
  <meta charset="UTF-8"/>
  <meta name="viewport" content="width=device-width, initial-scale=1.0"/>
  <title>Seed Filler 3D</title>
  <style>
    * { margin:0; padding:0; box-sizing:border-box; }
    html, body, #root { width:100%; height:100%; overflow:hidden; }
    body { background:#0a0a1a; font-family:'Segoe UI',system-ui,sans-serif; }
  </style>
</head>
<body>
  <div id="root"></div>
  <script type="module" src="/src/main.jsx"></script>
</body>
</html>
""")

# ============================================================
# 8. frontend/src/main.jsx
# ============================================================
w("frontend/src/main.jsx", """import React from 'react'
import ReactDOM from 'react-dom/client'
import App from './App'
import './App.css'

ReactDOM.createRoot(document.getElementById('root')).render(<App />)
""")

# ============================================================
# 9. frontend/src/App.css
# ============================================================
w("frontend/src/App.css", """.app { width:100vw; height:100vh; position:relative; }
.canvas-wrap { width:100%; height:100%; }

.hud { position:absolute; top:0; left:0; width:100%; height:100%; pointer-events:none; }
.hud > * { pointer-events:auto; }

.top-bar {
  display:flex; justify-content:space-between; align-items:center;
  padding:10px 16px; background:rgba(10,10,26,0.85);
  border-bottom:1px solid rgba(255,255,255,0.08);
}
.top-bar h1 { font-size:16px; color:#e0e0e0; font-weight:600; }
.top-left { display:flex; align-items:center; gap:10px; }
.top-right { display:flex; align-items:center; gap:10px; font-size:12px; color:#888; }
.mode-badge {
  padding:3px 12px; border-radius:10px; font-size:11px; font-weight:700; color:#fff;
  background:#555; transition:all .3s;
}
.mode-badge.SIM { background:#2196F3; }
.mode-badge.IDLE { background:#555; }
.ws-dot { width:8px; height:8px; border-radius:50%; }
.ws-dot.on { background:#4CAF50; box-shadow:0 0 6px #4CAF50; }
.ws-dot.off { background:#f44336; box-shadow:0 0 6px #f44336; }

.ctrl-panel {
  position:absolute; bottom:16px; left:50%; transform:translateX(-50%);
  display:flex; gap:6px; padding:8px 14px;
  background:rgba(10,10,26,0.9); border-radius:12px;
  border:1px solid rgba(255,255,255,0.1);
  backdrop-filter:blur(10px);
}
.btn {
  padding:7px 16px; border:none; border-radius:6px; cursor:pointer;
  font-size:12px; font-weight:700; color:#fff; transition:all .15s;
  white-space:nowrap;
}
.btn:hover { filter:brightness(1.2); transform:translateY(-1px); }
.btn:active { transform:translateY(0); }
.btn-green { background:#2e7d32; }
.btn-blue { background:#1565c0; }
.btn-red { background:#c62828; }
.btn-orange { background:#e65100; }
.btn-gray { background:#444; }

.terminal {
  position:absolute; top:56px; right:12px; width:280px;
  background:rgba(5,5,15,0.92); border-radius:8px;
  border:1px solid rgba(255,255,255,0.08);
  font-family:'Consolas','Courier New',monospace; font-size:10.5px;
  color:#00ff88; padding:10px 12px; line-height:1.55;
  max-height:340px; overflow-y:auto; pointer-events:auto;
  backdrop-filter:blur(8px);
}
.terminal .title { color:#e94560; font-weight:700; margin-bottom:6px; font-size:11px; }

.charts {
  position:absolute; bottom:70px; right:12px; display:grid;
  grid-template-columns:1fr 1fr; gap:4px; width:280px;
}
.chart-box {
  background:rgba(5,5,15,0.88); border-radius:6px; padding:4px;
  border:1px solid rgba(255,255,255,0.06); height:70px;
  backdrop-filter:blur(6px);
}
.chart-box canvas { width:100%!important; height:100%!important; }

.cam-presets {
  position:absolute; top:56px; left:12px; display:flex; flex-direction:column; gap:4px;
}
.cam-btn {
  padding:5px 10px; background:rgba(10,10,26,0.85); border:1px solid rgba(255,255,255,0.1);
  border-radius:6px; color:#aaa; font-size:11px; cursor:pointer; text-align:left;
  transition:all .15s;
}
.cam-btn:hover { background:rgba(30,30,60,0.9); color:#fff; }

.progress-bar {
  position:absolute; top:56px; left:50%; transform:translateX(-50%);
  display:flex; align-items:center; gap:8px; padding:6px 14px;
  background:rgba(10,10,26,0.88); border-radius:8px;
  border:1px solid rgba(255,255,255,0.08); font-size:11px; color:#ccc;
}
.progress-track {
  width:160px; height:8px; background:#222; border-radius:4px; overflow:hidden;
}
.progress-fill {
  height:100%; background:linear-gradient(90deg,#4CAF50,#8BC34A);
  border-radius:4px; transition:width .3s;
}

.toast {
  position:fixed; bottom:80px; left:50%; transform:translateX(-50%);
  padding:10px 20px; background:#c62828; color:#fff; border-radius:6px;
  font-size:13px; font-weight:600; z-index:999; box-shadow:0 4px 12px rgba(0,0,0,.4);
}
.toast.hide { display:none; }

::-webkit-scrollbar { width:4px; }
::-webkit-scrollbar-track { background:transparent; }
::-webkit-scrollbar-thumb { background:#333; border-radius:2px; }
""")

# ============================================================
# 10. frontend/src/App.jsx
# ============================================================
w("frontend/src/App.jsx", """import React, { useState, useEffect, useRef, useCallback } from 'react'
import { Canvas } from '@react-three/fiber'
import { OrbitControls } from '@react-three/drei'
import * as THREE from 'three'
import Scene3D from './components/Scene3D'
import useWebSocket from './hooks/useWebSocket'
import { Line } from 'react-chartjs-2'
import {
  Chart as ChartJS, LineElement, PointElement,
  LinearScale, CategoryScale, Filler
} from 'chart.js'
ChartJS.register(LineElement, PointElement, LinearScale, CategoryScale, Filler)

function App() {
  const { state, connected, send } = useWebSocket()
  const [toast, setToast] = useState(null)
  const camRef = useRef()

  useEffect(() => {
    if (toast) { const t = setTimeout(() => setToast(null), 3000); return () => clearTimeout(t) }
  }, [toast])

  const setCam = useCallback((pos, target) => {
    if (!camRef.current) return
    const c = camRef.current
    c.position.set(...pos)
    c.target.set(...target)
    c.update()
  }, [])

  return (
    <div className="app">
      <div className="canvas-wrap">
        <Canvas
          shadows
          camera={{ position:[5, 9, 9], fov:50, near:0.1, far:100 }}
          gl={{ antialias:true, alpha:false }}
          onCreated={({ camera }) => { camRef.current = camera }}
        >
          <color attach="background" args={['#0a0a1a']} />
          <fog attach="fog" args={['#0a0a1a', 20, 40]} />
          <Scene3D state={state} />
          <OrbitControls
            makeDefault
            target={[5, 0, 3]}
            maxPolarAngle={Math.PI / 2.1}
            minDistance={2}
            maxDistance={25}
          />
        </Canvas>
      </div>

      <div className="hud">
        <div className="top-bar">
          <div className="top-left">
            <h1>Seed Filler 3D</h1>
            <span className={'mode-badge ' + (state?.mode || 'IDLE')}>
              {state?.mode || 'IDLE'}
            </span>
          </div>
          <div className="top-right">
            <span>{state?.is_running ? 'RUNNING' : 'STOPPED'}</span>
            <span className={'ws-dot ' + (connected ? 'on' : 'off')} />
          </div>
        </div>

        {state && (
          <div className="progress-bar">
            <span>{state.sf_plant_count}/{state.sf_total}</span>
            <div className="progress-track">
              <div className="progress-fill" style={{
                width: (state.sf_total > 0 ? (state.sf_plant_count / state.sf_total * 100) : 0) + '%'
              }} />
            </div>
            <span>{state.sf_total > 0 ? (state.sf_plant_count / state.sf_total * 100).toFixed(1) : 0}%</span>
          </div>
        )}

        <div className="cam-presets">
          <button className="cam-btn" onClick={() => setCam([5, 9, 9], [5, 0, 3])}>Isometric</button>
          <button className="cam-btn" onClick={() => setCam([5, 14, 3.01], [5, 0, 3])}>Top Down</button>
          <button className="cam-btn" onClick={() => setCam([0.5, 3, -1], [2, 0, 0.5])}>Follow</button>
          <button className="cam-btn" onClick={() => setCam([10, 4, 6], [5, 0, 3])}>Side</button>
        </div>

        {state && <Terminal state={state} />}
        {state && <Charts state={state} />}

        <div className="ctrl-panel">
          <button className="btn btn-blue" onClick={() => send({ cmd:'start_sim' })}>START SIM</button>
          <button className="btn btn-red" onClick={() => send({ cmd:'stop' })}>STOP</button>
          <button className="btn btn-orange" onClick={() => send({ cmd:'reset' })}>RESET</button>
        </div>
      </div>

      {toast && <div className="toast">{toast}</div>}
    </div>
  )
}

function Terminal({ state }) {
  const s = state
  const barLen = 20
  const filled = Math.round(barLen * s.sf_plant_count / Math.max(1, s.sf_total))
  const bar = '#'.repeat(filled) + '-'.repeat(barLen - filled)
  const pct = s.sf_total > 0 ? (s.sf_plant_count / s.sf_total * 100).toFixed(1) : '0.0'
  const st = s.sf_stepper_pos > 0.5 ? 'DOWN' : 'UP'

  const text =
`STATE: ${s.sf_state}
MODE:  ${s.mode}
 ${'-'*32}
[FILLER]
Planted : ${s.sf_plant_count}/${s.sf_total}
[${bar}] ${pct}%

[STEPPER]
Pos     : ${(s.sf_stepper_pos*100).toFixed(0)}% (${st})
Timer   : ${s.sf_stepper_timer.toFixed(2)}s

[COMMAND]
Servo   : ${s.servo_deg}
PWM     : ${s.motor_pwm}
Dir     : ${s.motor_dir===1?'FWD':'REV'}

[POSITION]
X,Y     : (${s.rear_x.toFixed(2)}, ${s.rear_y.toFixed(2)})
Yaw     : ${(s.yaw*180/Math.PI).toFixed(1)} deg
Seg     : ${s.sf_current_seg}

[VELOCITY]
Lin     : ${s.v_linear.toFixed(2)} m/s
Ang     : ${s.w_angular.toFixed(2)} rad/s`

  return (
    <div className="terminal">
      <div className="title">TELEMETRY</div>
      <pre>{text}</pre>
    </div>
  )
}

function miniChart(data, color, label, yMin, yMax) {
  return {
    type: 'line',
    data: {
      labels: data.map((_,i) => i),
      datasets: [{
        data, borderColor: color, borderWidth: 1.2,
        pointRadius: 0, fill: true,
        backgroundColor: color.replace('1)', '0.1)'),
        tension: 0.3,
      }]
    },
    options: {
      responsive: true, maintainAspectRatio: false, animation: false,
      plugins: {
        legend: { display: false },
        title: { display: true, text: label, color: '#666', font: { size: 8 }, padding: 1 }
      },
      scales: {
        x: { display: false },
        y: { min: yMin, max: yMax, display: true,
          grid: { color: 'rgba(255,255,255,0.04)' },
          ticks: { color: '#555', font: { size: 7 }, maxTicksLimit: 3 }
        }
      }
    }
  }
}

function Charts({ state }) {
  const s = state
  return (
    <div className="charts">
      <div className="chart-box">
        <Line {...miniChart(s.history_v, 'rgba(33,150,243,1)', 'Vel m/s', -0.1, 1)} />
      </div>
      <div className="chart-box">
        <Line {...miniChart(s.history_w, 'rgba(244,67,54,1)', 'w rad/s', -2, 2)} />
      </div>
      <div className="chart-box">
        <Line {...miniChart(s.history_servo, 'rgba(76,175,80,1)', 'Steer', -40, 40)} />
      </div>
      <div className="chart-box">
        <Line {...miniChart(s.history_stepper, 'rgba(156,39,176,1)', 'Stepper', -0.1, 1.1)} />
      </div>
    </div>
  )
}

export default App
""")

# ============================================================
# 11. frontend/src/hooks/useWebSocket.js
# ============================================================
w("frontend/src/hooks/useWebSocket.js", """import { useState, useEffect, useRef, useCallback } from 'react'

const defaultState = {
  rear_x:0.5, rear_y:0.5, yaw:0, v_linear:0, w_angular:0,
  steer:0, servo_deg:75, motor_pwm:0, motor_dir:0,
  mode:'IDLE', is_running:false, robot_online:false, path_done:false,
  trajectory:[], history_v:[], history_w:[], history_servo:[], history_stepper:[],
  vision_detected:false, vision_confidence:0, vision_x:null, vision_y:null, vision_yaw:null,
  sf_state:'IDLE', sf_plant_count:0, sf_total:0,
  sf_stepper_pos:0, sf_stepper_timer:0, sf_stop_timer:0, sf_current_seg:0,
  sf_planted:[], sf_target:null, sf_last_look:null,
}

export default function useWebSocket() {
  const [state, setState] = useState(defaultState)
  const [connected, setConnected] = useState(false)
  const wsRef = useRef(null)
  const reconnectRef = useRef(null)

  const send = useCallback((data) => {
    if (wsRef.current && wsRef.current.readyState === WebSocket.OPEN) {
      wsRef.current.send(JSON.stringify(data))
    }
  }, [])

  useEffect(() => {
    let dead = false

    function connect() {
      if (dead) return
      const proto = location.protocol === 'https:' ? 'wss' : 'ws'
      const ws = new WebSocket(proto + '://' + location.host + '/ws')
      wsRef.current = ws

      ws.onopen = () => { setConnected(true) }

      ws.onclose = () => {
        setConnected(false)
        if (!dead) reconnectRef.current = setTimeout(connect, 1500)
      }

      ws.onerror = () => {
        setConnected(false)
        ws.close()
      }

      ws.onmessage = (e) => {
        try {
          const d = JSON.parse(e.data)
          if (d.type === 'state') {
            setState({
              rear_x: d.rear_x, rear_y: d.rear_y, yaw: d.yaw,
              v_linear: d.v_linear, w_angular: d.w_angular,
              steer: d.steer, servo_deg: d.servo_deg,
              motor_pwm: d.motor_pwm, motor_dir: d.motor_dir,
              mode: d.mode, is_running: d.is_running,
              robot_online: d.robot_online, path_done: d.path_done,
              trajectory: d.trajectory || [],
              history_v: d.history_v || [],
              history_w: d.history_w || [],
              history_servo: d.history_servo || [],
              history_stepper: d.history_stepper || [],
              vision_detected: d.vision_detected,
              vision_confidence: d.vision_confidence,
              vision_x: d.vision_x, vision_y: d.vision_y, vision_yaw: d.vision_yaw,
              sf_state: d.sf_state,
              sf_plant_count: d.sf_plant_count, sf_total: d.sf_total,
              sf_stepper_pos: d.sf_stepper_pos, sf_stepper_timer: d.sf_stepper_timer,
              sf_stop_timer: d.sf_stop_timer, sf_current_seg: d.sf_current_seg,
              sf_planted: d.sf_planted || [],
              sf_target: d.sf_target,
              sf_last_look: d.sf_last_look,
              path: d.path,
              plant_points: d.plant_points,
            })
          }
        } catch(err) { console.error(err) }
      }
    }

    connect()
    return () => { dead = true; clearTimeout(reconnectRef.current); wsRef.current?.close() }
  }, [])

  return { state, connected, send }
}
""")

# ============================================================
# 12. frontend/src/components/Scene3D.jsx
# ============================================================
w("frontend/src/components/Scene3D.jsx", """import React, { useRef, useMemo, useEffect } from 'react'
import * as THREE from 'three'
import Robot3D from './Robot3D'

const AW = 10, AH = 6
const LOOKAHEAD_R = 0.8

export default function Scene3D({ state }) {
  const robotRef = useRef()
  const target = useRef({ x: 0.5, z: 0.5, yaw: 0 })

  useEffect(() => {
    if (state) {
      target.current.x = state.rear_x
      target.current.z = state.rear_y
      target.current.yaw = -state.yaw
    }
  }, [state])

  const trajGeo = useMemo(() => {
    const geo = new THREE.BufferGeometry()
    const positions = new Float32Array(5000 * 3)
    const colors = new Float32Array(5000 * 3)
    geo.setAttribute('position', new THREE.BufferAttribute(positions, 3))
    geo.setAttribute('color', new THREE.BufferAttribute(colors, 3))
    geo.setDrawRange(0, 0)
    return geo
  }, [])

  useEffect(() => {
    if (!state || !state.trajectory || !trajGeo) return
    const traj = state.trajectory
    const pos = trajGeo.attributes.position.array
    const col = trajGeo.attributes.color.array
    const n = Math.min(traj.length, 5000)
    for (let i = 0; i < n; i++) {
      pos[i*3]   = traj[i][0]
      pos[i*3+1] = 0.005
      pos[i*3+2] = traj[i][1]
      const t = i / n
      col[i*3]   = 0.1 + 0.5 * t
      col[i*3+1] = 0.3 * (1-t)
      col[i*3+2] = 0.8 * (1-t) + 0.2
    }
    trajGeo.attributes.position.needsUpdate = true
    trajGeo.attributes.color.needsUpdate = true
    trajGeo.setDrawRange(0, n)
  }, [state?.trajectory, trajGeo])

  const gridGeo = useMemo(() => {
    const pts = []
    for (let x = 0; x <= AW; x++) { pts.push(x, 0.002, 0, x, 0.002, AH) }
    for (let z = 0; z <= AH; z++) { pts.push(0, 0.002, z, AW, 0.002, z) }
    const geo = new THREE.BufferGeometry()
    geo.setAttribute('position', new THREE.Float32BufferAttribute(pts, 3))
    return geo
  }, [])

  const boundGeo = useMemo(() => {
    const pts = [0,0.01,0, AW,0.01,0, AW,0.01,AH, 0,0.01,AH, 0,0.01,0]
    const geo = new THREE.BufferGeometry()
    geo.setAttribute('position', new THREE.Float32BufferAttribute(pts, 3))
    return geo
  }, [])

  const pathGeo = useMemo(() => {
    if (!state?.path) return new THREE.BufferGeometry()
    const pts = []
    for (const p of state.path) pts.push(p[0], 0.003, p[1])
    const geo = new THREE.BufferGeometry()
    geo.setAttribute('position', new THREE.Float32BufferAttribute(pts, 3))
    return geo
  }, [state?.path])

  const lookGeo = useMemo(() => {
    const pts = []
    const seg = 64
    for (let i = 0; i <= seg; i++) {
      const a = (i / seg) * Math.PI * 2
      pts.push(Math.cos(a) * LOOKAHEAD_R, 0.006, Math.sin(a) * LOOKAHEAD_R)
    }
    const geo = new THREE.BufferGeometry()
    geo.setAttribute('position', new THREE.Float32BufferAttribute(pts, 3))
    return geo
  }, [])

  const plantPositions = useMemo(() => {
    if (!state?.plant_points) return []
    return state.plant_points.map(p => [p[0], 0.02, p[1]])
  }, [state?.plant_points])

  const plantedPositions = useMemo(() => {
    if (!state?.sf_planted) return []
    return state.sf_planted.map(p => [p[0], 0.04, p[1]])
  }, [state?.sf_planted])

  const targetPos = state?.sf_target ? [state.sf_target[0], 0.03, state.sf_target[1]] : null
  const lookPos = state?.sf_last_look ? [state.sf_last_look[0], 0.007, state.sf_last_look[1]] : null

  return (
    <>
      <ambientLight intensity={0.4} />
      <directionalLight
        position={[8, 12, 6]} intensity={1.2}
        castShadow
        shadow-mapSize-width={2048}
        shadow-mapSize-height={2048}
        shadow-camera-left={-12} shadow-camera-right={12}
        shadow-camera-top={8} shadow-camera-bottom={-8}
        shadow-camera-near={0.5} shadow-camera-far={30}
      />
      <directionalLight position={[-5, 8, -4]} intensity={0.3} />

      <mesh rotation={[-Math.PI/2, 0, 0]} position={[AW/2, -0.001, AH/2]} receiveShadow>
        <planeGeometry args={[30, 20]} />
        <meshStandardMaterial color="#0d0d1a" roughness={1} />
      </mesh>

      <mesh rotation={[-Math.PI/2, 0, 0]} position={[AW/2, 0, AH/2]} receiveShadow>
        <planeGeometry args={[AW, AH]} />
        <meshStandardMaterial color="#1a3a15" roughness={0.95} />
      </mesh>

      <lineSegments geometry={gridGeo}>
        <lineBasicMaterial color="#2a4a25" transparent opacity={0.5} />
      </lineSegments>

      <lineSegments geometry={boundGeo}>
        <lineBasicMaterial color="#ffffff" transparent opacity={0.25} />
      </lineSegments>

      {state?.path && (
        <line geometry={pathGeo}>
          <lineBasicMaterial color="#00e5ff" transparent opacity={0.5} linewidth={1} />
        </line>
      )}

      {state?.path?.map((p, i) => (
        <mesh key={'wp'+i} position={[p[0], 0.008, p[1]]}>
          <sphereGeometry args={[0.03, 8, 8]} />
          <meshStandardMaterial color="#00e5ff" emissive="#00e5ff" emissiveIntensity={0.3} />
        </mesh>
      ))}

      {plantPositions.map((p, i) => (
        <mesh key={'pp'+i} position={p}>
          <cylinderGeometry args={[0.04, 0.04, 0.02, 8]} />
          <meshStandardMaterial color="#ff9800" emissive="#ff6600" emissiveIntensity={0.2} />
        </mesh>
      ))}

      {plantedPositions.map((p, i) => (
        <mesh key={'pl'+i} position={p}>
          <coneGeometry args={[0.04, 0.06, 6]} />
          <meshStandardMaterial color="#4CAF50" emissive="#2e7d32" emissiveIntensity={0.3} />
        </mesh>
      ))}

      {targetPos && (
        <mesh position={targetPos}>
          <octahedronGeometry args={[0.06, 0]} />
          <meshStandardMaterial color="#f44336" emissive="#f44336" emissiveIntensity={0.6} />
        </mesh>
      )}

      {lookPos && (
        <mesh position={lookPos}>
          <sphereGeometry args={[0.035, 8, 8]} />
          <meshStandardMaterial color="#ff1744" emissive="#ff1744" emissiveIntensity={0.5} />
        </mesh>
      )}

      <line geometry={trajGeo}>
        <lineBasicMaterial vertexColors transparent opacity={0.8} />
      </line>

      <Robot3D
        ref={robotRef}
        target={target.current}
        steer={state?.steer || 0}
        sfState={state?.sf_state || 'IDLE'}
        stepperPos={state?.sf_stepper_pos || 0}
        mode={state?.mode || 'IDLE'}
      />

      <group position={[target.current.x, 0, target.current.z]}>
        <line geometry={lookGeo}>
          <lineBasicMaterial color="#2196F3" transparent opacity={0.35} />
        </line>
      </group>

      <group position={[-0.5, 0.01, -0.5]}>
        <line>
          <bufferGeometry>
            <bufferAttribute
              attach="attributes-position"
              array={new Float32Array([0,0,0, 0.5,0,0])}
              count={2} itemSize={3}
            />
          </bufferGeometry>
          <lineBasicMaterial color="#f44336" />
        </line>
        <line>
          <bufferGeometry>
            <bufferAttribute
              attach="attributes-position"
              array={new Float32Array([0,0,0, 0,0,0.5])}
              count={2} itemSize={3}
            />
          </bufferGeometry>
          <lineBasicMaterial color="#4CAF50" />
        </line>
      </group>
    </>
  )
}
""")

# ============================================================
# 13. frontend/src/components/Robot3D.jsx
# ============================================================
w("frontend/src/components/Robot3D.jsx", """import React, { useRef, forwardRef, useImperativeHandle } from 'react'
import * as THREE from 'three'
import { useFrame } from '@react-three/fiber'

const BL = 0.38415
const BW = 0.09622
const BH = 0.04
const WR = 0.032
const WW = 0.033
const WL = 0.065
const WB = 0.2365

function bodyColor(sfState, mode) {
  if (sfState === 'DONE') return '#4CAF50'
  if (['STEPPER_DOWN','HOLDING','STEPPER_UP'].includes(sfState)) return '#E040FB'
  if (['STOPPING','WAITING','APPROACHING'].includes(sfState)) return '#FF8C00'
  if (sfState === 'MOVING') return '#FFD700'
  if (mode === 'SIM') return '#2196F3'
  if (mode === 'CEILING') return '#9C27B0'
  return '#777777'
}

function lerpAngle(a, b, t) {
  let d = b - a
  while (d > Math.PI) d -= 2 * Math.PI
  while (d < -Math.PI) d += 2 * Math.PI
  return a + d * t
}

const Robot3D = forwardRef(function Robot3D({ target, steer, sfState, stepperPos, mode }, ref) {
  const groupRef = useRef()
  const steerFLRef = useRef()
  const steerFRRef = useRef()
  const stepperRef = useRef()
  const colorRef = useRef('#777')

  useImperativeHandle(ref, () => groupRef.current)

  useFrame((_, delta) => {
    if (!groupRef.current) return
    const g = groupRef.current
    const speed = 10
    const f = 1 - Math.exp(-speed * delta)

    g.position.x = THREE.MathUtils.lerp(g.position.x, target.x, f)
    g.position.z = THREE.MathUtils.lerp(g.position.z, target.z, f)
    g.rotation.y = lerpAngle(g.rotation.y, target.yaw, f)

    const targetSteer = -steer
    if (steerFLRef.current) {
      steerFLRef.current.rotation.y = lerpAngle(steerFLRef.current.rotation.y, targetSteer, f)
    }
    if (steerFRRef.current) {
      steerFRRef.current.rotation.y = lerpAngle(steerFRRef.current.rotation.y, targetSteer, f)
    }

    if (stepperRef.current) {
      const currentH = stepperRef.current.scale.y
      const targetH = 0.2 + stepperPos * 1.5
      stepperRef.current.scale.y = THREE.MathUtils.lerp(currentH, targetH, f)
      stepperRef.current.position.y = BH/2 - stepperRef.current.scale.y / 2
    }

    const c = bodyColor(sfState, mode)
    if (colorRef.current !== c) {
      colorRef.current = c
      g.traverse(child => {
        if (child.isMesh && child.userData.isBody) {
          child.material.color.set(c)
          child.material.emissive.set(c)
          child.material.emissiveIntensity = 0.15
        }
      })
    }
  })

  const rearL = [0, BW/2 + WW/2]
  const rearR = [0, -(BW/2 + WW/2)]
  const frontL = [WB, BW/2 + WW/2]
  const frontR = [WB, -(BW/2 + WW/2)]

  return (
    <group ref={groupRef} position={[target.x, 0, target.z]} rotation-y={target.yaw} castShadow>
      <mesh position={[BL/2, BH/2, 0]} castShadow userData={{ isBody: true }}>
        <boxGeometry args={[BL, BH, BW]} />
        <meshStandardMaterial color="#777" roughness={0.6} metalness={0.3} />
      </mesh>

      <mesh position={[BL + 0.04, BH/2, 0]}>
        <coneGeometry args={[0.02, 0.06, 4]} />
        <meshStandardMaterial color="#fff" emissive="#fff" emissiveIntensity={0.3} />
      </mesh>

      <Wheel position={rearL} />
      <Wheel position={rearR} />

      <group ref={steerFLRef} position={frontL}>
        <Wheel position={[0, 0]} />
      </group>

      <group ref={steerFRRef} position={frontR}>
        <Wheel position={[0, 0]} />
      </group>

      <group position={[BL * 0.55, BH/2, 0]}>
        <mesh ref={stepperRef} castShadow>
          <cylinderGeometry args={[0.008, 0.008, 0.2, 8]} />
          <meshStandardMaterial color="#E040FB" emissive="#E040FB" emissiveIntensity={0.4} />
        </mesh>
        <mesh position={[0, -0.15, 0]} castShadow>
          <boxGeometry args={[0.025, 0.01, 0.025]} />
          <meshStandardMaterial color="#E040FB" emissive="#E040FB" emissiveIntensity={0.5} />
        </mesh>
      </group>
    </group>
  )
})

function Wheel({ position }) {
  return (
    <mesh
      position={[position[0], WR, position[1]]}
      rotation={[Math.PI/2, 0, 0]}
      castShadow
    >
      <cylinderGeometry args={[WR, WR, WW, 12]} />
      <meshStandardMaterial color="#1a1a1a" roughness={0.8} metalness={0.2} />
    </mesh>
  )
}

export default Robot3D
""")

# ============================================================
# SELESAI
# ============================================================
print(f"\n{'='*50}")
print(f"  SEMUA 13 FILE TELAH DIBUAT!")
print(f"{'='*50}")
print(f"""
  Struktur folder:
  {BASE}/
  +-- backend/
  |   +-- requirements.txt
  |   +-- config.py
  |   +-- controller.py
  |   +-- app.py
  +-- frontend/
      +-- package.json
      +-- vite.config.js
      +-- index.html
      +-- src/
          +-- main.jsx
          +-- App.jsx
          +-- App.css
          +-- hooks/
          |   +-- useWebSocket.js
          +-- components/
              +-- Scene3D.jsx
              +-- Robot3D.jsx
""")
print(f"{'='*50}")
print(f"  LANGKAH SELANJUTNYA:")
print(f"{'='*50}")
print(f"""
  1. Install backend:
     cd {BASE}/backend
     pip install -r requirements.txt

  2. Install frontend:
     cd {BASE}/frontend
     npm install

  3. Jalankan (buka 2 terminal):

     Terminal 1:
       cd {BASE}/backend
       python app.py

     Terminal 2:
       cd {BASE}/frontend
       npm run dev

  4. Buka browser:
     http://localhost:5173

  5. Klik tombol START SIM
""")