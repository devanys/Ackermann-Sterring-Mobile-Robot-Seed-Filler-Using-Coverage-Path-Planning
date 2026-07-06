import math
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
        if seg_len < MIN_STRAIGHT_LEN: continue
        dx, dy = x2-x1, y2-y1
        margin = CORNER_AVOID_DIST
        if margin * 2 >= seg_len: continue
        effective_len = seg_len - margin * 2
        num_plants = int(effective_len / PLANT_SPACING)
        if num_plants <= 0: continue
        for j in range(num_plants):
            t = (margin + (j + 0.5) * PLANT_SPACING) / seg_len
            plant_pts.append((x1 + t*dx, y1 + t*dy))
    return plant_pts

def find_lookahead(path, pos, lookahead, start_seg, heading, max_seg_look=10):
    px, py = pos; hx, hy = heading; n = len(path); candidates = []
    end_seg = min(n - 1, start_seg + max_seg_look)
    if start_seg >= n - 1: return np.array(path[-1]), n - 2
    for i in range(start_seg, end_seg):
        x1, y1 = path[i]; x2, y2 = path[i + 1]; dx, dy = x2 - x1, y2 - y1; a = dx * dx + dy * dy
        if a < 1e-12: continue
        b = 2 * (dx * (x1 - px) + dy * (y1 - py)); c = (x1 - px) ** 2 + (y1 - py) ** 2 - lookahead ** 2
        disc = b * b - 4 * a * c
        if disc < 0: continue
        sqrt_disc = math.sqrt(disc)
        for t in [(-b - sqrt_disc) / (2 * a), (-b + sqrt_disc) / (2 * a)]:
            if 0.0 <= t <= 1.0:
                lx, ly = x1 + t * dx, y1 + t * dy
                if (lx - px) * hx + (ly - py) * hy > 1e-9: candidates.append((i, t, np.array([lx, ly])))
    if candidates:
        i_best, t_best, p_best = min(candidates, key=lambda k: (k[0], k[1])); return p_best, i_best
    try:
        if start_seg < n - 1:
            x1, y1 = path[start_seg]; x2, y2 = path[start_seg + 1]; dx, dy = x2 - x1, y2 - y1; s2 = dx * dx + dy * dy
            if s2 < 1e-12: return find_lookahead(path, pos, lookahead, start_seg + 1, heading, max_seg_look)
            sl = math.sqrt(s2); t0 = ((px - x1) * dx + (py - y1) * dy) / s2; t_tar = min(1.0, max(0.0, t0) + lookahead / sl)
            vx, vy = x1+t_tar*dx, y1+t_tar*dy
            if (vx - px) * hx + (vy - py) * hy <= 0: t_tar = min(1.0, t_tar + 0.001); vx, vy = x1+t_tar*dx, y1+t_tar*dy
            return np.array([vx, vy]), start_seg
    except: pass
    return np.array(path[-1]), n - 2

def pure_pursuit(path, rear_pos, yaw, lookahead, wheelbase, max_steer_rad, start_seg):
    try:
        heading = (math.cos(yaw), math.sin(yaw))
        look_pt, seg_idx = find_lookahead(path, rear_pos, lookahead, start_seg, heading)
        dx = look_pt[0] - rear_pos[0]; dy = look_pt[1] - rear_pos[1]
        xf = math.cos(yaw)*dx + math.sin(yaw)*dy; yl = -math.sin(yaw)*dx + math.cos(yaw)*dy
        if not (math.isfinite(xf) and math.isfinite(yl)): return 0.0, look_pt, seg_idx
        if xf <= 0.0:
            look_pt, seg_idx = find_lookahead(path, rear_pos, lookahead, min(start_seg+1, len(path)-2), heading)
            dx = look_pt[0]-rear_pos[0]; dy = look_pt[1]-rear_pos[1]
            xf = math.cos(yaw)*dx + math.sin(yaw)*dy; yl = -math.sin(yaw)*dx + math.cos(yaw)*dy
        if abs(xf) < 1e-9 and abs(yl) < 1e-9: return 0.0, look_pt, seg_idx
        curvature = 2.0 * yl / (lookahead**2); steer = math.atan(curvature * wheelbase)
        return max(-max_steer_rad, min(max_steer_rad, steer)), look_pt, seg_idx
    except: return 0.0, np.array([rear_pos[0], rear_pos[1]]), start_seg

def map_steering_to_servo(steer_rad, max_steer_rad):
    n = steer_rad / max_steer_rad if max_steer_rad != 0 else 0
    if INVERT_STEER: n = -n
    if n < 0: a = SERVO_CENTER + (n * (SERVO_CENTER - SERVO_LEFT_LIMIT))
    else: a = SERVO_CENTER + (n * (SERVO_RIGHT_LIMIT - SERVO_CENTER))
    return int(max(SERVO_LEFT_LIMIT, min(SERVO_RIGHT_LIMIT, a)))

class RobotController:
    def __init__(self): self.reset()

    def reset(self):
        self.rear_x = 0.5; self.rear_y = 0.5; self.yaw = 0.0
        self.v_linear = 0.0; self.w_angular = 0.0; self.steer = 0.0; self.prev_steer = 0.0
        self.servo_deg = SERVO_CENTER; self.motor_pwm = 0; self.motor_dir = 1
        self.mode = MODE_IDLE; self.is_running = False; self.path_done = False; self.robot_online = False
        self.trajectory = [(0.5, 0.5)]
        self.history_v = [0]*HISTORY_LEN; self.history_enc1 = [0]*HISTORY_LEN; self.history_enc2 = [0]*HISTORY_LEN
        self.history_servo = [0]*HISTORY_LEN; self.history_stepper = [0]*HISTORY_LEN
        self.vision_detected = False; self.vision_confidence = 0.0; self.vision_x = None; self.vision_y = None; self.vision_yaw = None
        self.record_session = False; self.session_data = []; self.hw_cmd_success = False; self.hw_cmd_count = 0; self.hw_fail_count = 0
        self.sf_state = SF_IDLE; self.sf_plant_idx = 0; self.sf_planted = []; self.sf_plant_count = 0; self.sf_total = 0
        self.sf_stepper_pos = 0.0; self.sf_stepper_timer = 0.0; self.sf_stop_timer = 0.0; self.sf_current_seg = 0
        self.sf_last_look = None; self.sf_target = None
        self.path = generate_path(); self.plant_points = generate_plant_points(self.path); self.sf_total = len(self.plant_points)

    def _update_filler(self):
        s = self.sf_state; max_steer = math.radians(MAX_STEER_DEG)
        if self.sf_plant_idx >= self.sf_total:
            self.sf_state = SF_DONE; self.path_done = True; self.is_running = False; return 0.0, 0.0, False
        tx, ty = self.plant_points[self.sf_plant_idx]; dist = math.hypot(tx - self.rear_x, ty - self.rear_y)
        self.sf_target = [tx, ty]
        if s == SF_MOVING:
            if dist < 0.6: self.sf_state = SF_APPROACHING
            desired, lp, seg = pure_pursuit(self.path, (self.rear_x, self.rear_y), self.yaw, LOOKAHEAD, WHEELBASE, max_steer, self.sf_current_seg)
            self.sf_current_seg = max(self.sf_current_seg, min(seg, self.sf_current_seg + 1)); self.sf_last_look = [float(lp[0]), float(lp[1])]
            return V_BASE, desired, True
        elif s == SF_APPROACHING:
            desired, lp, seg = pure_pursuit(self.path, (self.rear_x, self.rear_y), self.yaw, LOOKAHEAD, WHEELBASE, max_steer, self.sf_current_seg)
            self.sf_current_seg = max(self.sf_current_seg, min(seg, self.sf_current_seg + 1)); self.sf_last_look = [float(lp[0]), float(lp[1])]
            v_slow = V_BASE * max(0.2, dist / 0.6)
            if dist < 0.12 and abs(self.steer) < math.radians(8.0): self.sf_state = SF_STOPPING; self.sf_stop_timer = 0; return 0.0, 0.0, True
            return v_slow, desired, True
        elif s == SF_STOPPING:
            self.sf_stop_timer += DT
            if self.sf_stop_timer > 0.2: self.sf_state = SF_STEPPER_DOWN; self.sf_stepper_timer = 0
            return 0.0, 0.0, True
        elif s == SF_STEPPER_DOWN:
            self.sf_stepper_timer += DT; self.sf_stepper_pos = min(1.0, self.sf_stepper_timer / STEPPER_DOWN_TIME)
            if self.sf_stepper_timer >= STEPPER_DOWN_TIME: self.sf_stepper_pos = 1.0; self.sf_state = SF_HOLDING; self.sf_stepper_timer = 0
            return 0.0, 0.0, True
        elif s == SF_HOLDING:
            self.sf_stepper_timer += DT
            if self.sf_stepper_timer >= STEPPER_HOLD_TIME: self.sf_state = SF_STEPPER_UP; self.sf_stepper_timer = 0
            return 0.0, 0.0, True
        elif s == SF_STEPPER_UP:
            self.sf_stepper_timer += DT; self.sf_stepper_pos = max(0.0, 1.0 - self.sf_stepper_timer / STEPPER_UP_TIME)
            if self.sf_stepper_timer >= STEPPER_UP_TIME: self.sf_stepper_pos = 0.0; self.sf_state = SF_WAITING; self.sf_stepper_timer = 0
            return 0.0, 0.0, True
        elif s == SF_WAITING:
            self.sf_stepper_timer += DT
            if self.sf_stepper_timer >= STEPPER_WAIT_TIME:
                self.sf_planted.append((tx, ty)); self.sf_plant_count = len(self.sf_planted); self.sf_plant_idx += 1; self.sf_state = SF_MOVING
            return 0.0, 0.0, True
        return 0.0, 0.0, False

    def tick(self):
        if not self.is_running or self.path_done: return
        max_steer = math.radians(MAX_STEER_DEG)
        v_cmd, steer_cmd, motor_on = self._update_filler()
        max_ds = MAX_STEER_RATE * DT; ds = steer_cmd - self.prev_steer
        if ds > max_ds: steer_cmd = self.prev_steer + max_ds
        elif ds < -max_ds: steer_cmd = self.prev_steer - max_ds
        self.prev_steer = steer_cmd; self.steer = steer_cmd
        self.servo_deg = map_steering_to_servo(steer_cmd, max_steer)
        sf = max(0.3, 1.0 - (abs(steer_cmd)/max_steer)*0.6) if max_steer != 0 else 1.0
        self.motor_pwm = int(MOTOR_PWM_MAX * sf * (v_cmd/V_BASE)) if V_BASE != 0 else 0
        self.motor_pwm = max(0, min(MOTOR_PWM_MAX, self.motor_pwm)); self.motor_dir = 1 

        if self.mode == MODE_SIM and motor_on and v_cmd > 0.01:
            omega = (v_cmd / WHEELBASE) * math.tan(steer_cmd) if WHEELBASE != 0 else 0
            if math.isfinite(omega):
                self.rear_x += v_cmd * math.cos(self.yaw) * DT; self.rear_y += v_cmd * math.sin(self.yaw) * DT; self.yaw += omega * DT
                while self.yaw > math.pi: self.yaw -= 2*math.pi
                while self.yaw < -math.pi: self.yaw += 2*math.pi

        self.v_linear = v_cmd if self.mode == MODE_SIM else 0
        self.w_angular = (v_cmd / WHEELBASE) * math.tan(steer_cmd) if (WHEELBASE != 0 and self.mode == MODE_SIM) else 0
        self.history_v.append(self.v_linear); self.history_enc1.append(0); self.history_enc2.append(0)
        self.history_servo.append(self.servo_deg - SERVO_CENTER); self.history_stepper.append(self.sf_stepper_pos)
        if len(self.history_v) > HISTORY_LEN:
            self.history_v = self.history_v[-HISTORY_LEN:]; self.history_enc1 = self.history_enc1[-HISTORY_LEN:]
            self.history_enc2 = self.history_enc2[-HISTORY_LEN:]; self.history_servo = self.history_servo[-HISTORY_LEN:]
            self.history_stepper = self.history_stepper[-HISTORY_LEN:]
        self.trajectory.append((self.rear_x, self.rear_y))
        if len(self.trajectory) > MAX_TRAJ_POINTS: self.trajectory = self.trajectory[-MAX_TRAJ_POINTS:]
        if self.record_session: self.session_data.append([self.v_linear, 0, 0, self.servo_deg - SERVO_CENTER, self.sf_stepper_pos, self.sf_state])

    def get_state(self):
        return {
            "rear_x": self.rear_x, "rear_y": self.rear_y, "yaw": self.yaw,
            "v_linear": self.v_linear, "w_angular": self.w_angular,
            "steer": self.steer, "servo_deg": self.servo_deg,
            "motor_pwm": self.motor_pwm, "motor_dir": self.motor_dir,
            "mode": self.mode, "is_running": self.is_running,
            "robot_online": self.robot_online, "path_done": self.path_done,
            "trajectory": self.trajectory[-400:],
            "history_v": list(self.history_v), "history_enc1": list(self.history_enc1), "history_enc2": list(self.history_enc2),
            "history_servo": list(self.history_servo), "history_stepper": list(self.history_stepper),
            "vision_detected": self.vision_detected, "vision_confidence": self.vision_confidence,
            "vision_x": self.vision_x, "vision_y": self.vision_y, "vision_yaw": self.vision_yaw,
            "sf_state": self.sf_state, "sf_plant_count": self.sf_plant_count, "sf_total": self.sf_total,
            "sf_stepper_pos": self.sf_stepper_pos, "sf_stepper_timer": self.sf_stepper_timer,
            "sf_stop_timer": self.sf_stop_timer, "sf_current_seg": self.sf_current_seg,
            "sf_planted": self.sf_planted[-300:], "sf_target": self.sf_target, "sf_last_look": self.sf_last_look,
            "hw_cmd_success": self.hw_cmd_success, "hw_cmd_count": self.hw_cmd_count, "hw_fail_count": self.hw_fail_count,
        }