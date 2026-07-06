import asyncio
import json
import traceback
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
    print("[BACKEND] Control loop dimulai...")
    while running:
        try:
            ctrl.tick()
            state = ctrl.get_state()
            state["type"] = "state"
            state["path"] = ctrl.path.tolist()
            state["plant_points"] = ctrl.plant_points
            await mgr.broadcast(state)
        except Exception as e:
            print(f"[BACKEND ERROR] {e}")
            traceback.print_exc() # Ini akan mencetak error lengkap di terminal
        await asyncio.sleep(DT)

@app.on_event("startup")
async def on_start():
    global running
    running = True
    asyncio.create_task(loop())
    print(f"\n{'='*45}")
    print(f"  SEED FILLER 3D BACKEND AKTIF")
    print(f"  http://{SERVER_HOST}:{SERVER_PORT}")
    print(f"  Plant Points: {ctrl.sf_total}")
    print(f"{'='*45}\n")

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
                print("[WS] Mode: SIMULATION dimulai")
            elif cmd == "stop":
                ctrl.is_running = False; ctrl.mode = MODE_IDLE; ctrl.sf_state = SF_IDLE
                print("[WS] Mode: STOPPED")
            elif cmd == "reset":
                ctrl.reset()
                print("[WS] Mode: RESET")
            elif cmd == "toggle_log":
                ctrl.record_session = not ctrl.record_session
                if ctrl.record_session: ctrl.session_data = []
    except WebSocketDisconnect:
        mgr.disconnect(ws)
    except Exception as e:
        print(f"[WS ERROR] {e}")
        mgr.disconnect(ws)

if __name__ == "__main__":
    import uvicorn
    uvicorn.run(app, host=SERVER_HOST, port=SERVER_PORT)