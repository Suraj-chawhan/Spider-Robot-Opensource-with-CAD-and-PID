"""
SPIDER ROBOT - MuJoCo simulation: 8 x MG90S (hip + knee per leg), PID servos, gaits, export to ESP32.

Run the 3D viewer:
    uv run spider_sim.py                 (add --demo to play the first-test sequence)
Keys in the viewer:
    1 walk   2 back   3 turn left   4 turn right   5 hi      6 dance   7 sit
    8 nap    9 float  Q pushup      W bow          E wiggle  T stretch  0 stand
    D demo   + / - faster / slower   R reset
Headless test (distance, heading, tilt, torque):
    uv run spider_sim.py --test all --seconds 4
Render frame strips to PNG:
    uv run spider_sim.py --render all --seconds 3
Export gait tables for the ESP32 (servo degrees, 90 = leg straight out / foot straight down):
    uv run spider_sim.py --export-arduino
Train (optimise) the walk and turn gaits:
    uv run tools/train_gait.py
"""
from __future__ import annotations
import argparse, json, math, os, time
from dataclasses import dataclass, field, replace
import numpy as np
import mujoco

HERE = os.path.dirname(os.path.abspath(__file__))
MODEL = os.path.join(HERE, "spider.xml")
TRAINED = os.path.join(HERE, "trained_gaits.json")
LEGS = ("FR", "FL", "BR", "BL")
JOINTS = [f"{j}_{k}" for k in LEGS for j in ("hip", "knee")]   # FR hip, FR knee, FL hip, FL knee, ...
N = len(JOINTS)                                                  # 8
D2R = math.pi / 180

def H(k): return 2 * LEGS.index(k)          # index of a leg's hip in the 8-vector
def K(k): return 2 * LEGS.index(k) + 1      # index of a leg's knee

# ------------------------------------------------------------------ servo / PID
@dataclass
class ServoPID:
    """MG90S approximated as a PID position servo with torque and speed limits."""
    kp: float = 2.2           # N*m per rad
    ki: float = 1.0           # N*m per rad*s
    kd: float = 0.010         # N*m per rad/s (on measured speed, no derivative kick)
    torque_max: float = 0.19  # MG90S stall ~1.9-2.2 kg*cm at 5 V
    speed_max: float = 10.5   # rad/s (0.1 s / 60 deg)
    i_max: float = 0.06       # anti-windup clamp on the integral term (N*m)
    integ: np.ndarray = field(default_factory=lambda: np.zeros(N))
    target: np.ndarray = field(default_factory=lambda: np.zeros(N))

    def reset(self, q):
        self.integ[:] = 0.0
        self.target[:] = q

    def step(self, goal, q, qd, dt):
        step = self.speed_max * dt                       # the real servo can't move faster than this
        self.target += np.clip(goal - self.target, -step, step)
        e = self.target - q
        self.integ = np.clip(self.integ + self.ki * e * dt, -self.i_max, self.i_max)
        tau = self.kp * e + self.integ - self.kd * qd
        return np.clip(tau, -self.torque_max, self.torque_max)

# ------------------------------------------------------------------ gaits
# Every move: f(t) -> 8 target angles (rad) ordered FR hip, FR knee, FL hip, FL knee, BR..., BL...
#   hip  0 = leg straight out sideways, + = foot forward
#   knee 0 = foot straight down,        + = toe out and up (lifts the foot; body lowers on that corner)

def smooth01(x):
    x = min(max(x, 0.0), 1.0)
    return 0.5 - 0.5 * math.cos(math.pi * x)

def stance_swing(p, amp, duty):
    """Hip angle and swing fraction for one leg cycle, p in [0,1).
    Stance (foot on the ground pushes back) for `duty` of the cycle, then a quick swing forward."""
    p %= 1.0
    if p < duty:
        return amp * math.cos(math.pi * p / duty), 0.0
    s = (p - duty) / (1 - duty)
    return -amp * math.cos(math.pi * s), s

@dataclass
class GaitParams:
    freq: float = 1.2              # cycles per second
    hip_amp: float = 20 * D2R      # hip swing amplitude
    knee_lift: float = 35 * D2R    # knee angle at the top of the swing
    knee_stance: float = 0.0       # knee angle while the foot is on the ground (body height)
    duty: float = 0.55             # fraction of the cycle in stance
    phase: tuple = (0.0, 0.5, 0.5, 0.0)   # FR, FL, BR, BL - diagonal trot

WALK = GaitParams()
TURN = GaitParams(freq=1.0, hip_amp=18 * D2R, knee_lift=35 * D2R, duty=0.55)

def load_trained():
    """Use the gaits found by tools/train_gait.py if they exist."""
    global WALK, TURN
    if os.path.exists(TRAINED):
        data = json.load(open(TRAINED))
        for name, g in (("walk", "WALK"), ("turn", "TURN")):
            if name in data:
                p = data[name]
                globals()[g] = GaitParams(freq=p["freq"], hip_amp=p["hip_amp_deg"] * D2R,
                                          knee_lift=p["knee_lift_deg"] * D2R,
                                          knee_stance=p.get("knee_stance_deg", 0) * D2R, duty=p["duty"])
load_trained()

def gait_walk(t, g=None, direction=1.0, side=(1.0, 1.0)):
    """direction +1 forward, -1 backward. side=(right, left) scales the hip swing for turning."""
    g = g or WALK
    out = np.zeros(N)
    for i, k in enumerate(LEGS):
        p = direction * g.freq * t + g.phase[i]
        hip, s = stance_swing(p, g.hip_amp, g.duty)
        out[H(k)] = hip * (side[0] if k.endswith("R") else side[1])
        out[K(k)] = g.knee_stance + (g.knee_lift - g.knee_stance) * math.sin(math.pi * s) if s > 0 else g.knee_stance
    return out

def pose(**deg):
    """Build an 8-vector from keyword degrees, e.g. pose(FR_knee=40, BL_hip=-10)."""
    out = np.zeros(N)
    for name, val in deg.items():
        k, j = name.split("_")
        out[(H if j == "hip" else K)(k)] = val * D2R
    return out

def gait_stand(t):
    return np.zeros(N)

def gait_hi(t):
    """Say hi, 4.8 s, ends back in the stand pose (so the leg is never left in the air):
       0.0-0.7 s  shift the weight onto FL + BR + BL (feet step so the body sits inside the triangle)
       0.5-1.2 s  lift the front-right foot
       1.2-3.4 s  wave: hip swings side to side 3 times while the knee bobs a little
       3.4-4.8 s  lower the foot, weight back onto four feet."""
    k_in = smooth01(t / 0.7) * (1.0 - smooth01((t - 3.9) / 0.7))      # weight-shift amount
    lift = smooth01((t - 0.5) / 0.7) * (1.0 - smooth01((t - 3.6) / 0.8))
    tw = max(t - 1.2, 0.0)
    env = smooth01(tw / 0.4) * (1.0 - smooth01((t - 3.0) / 0.4))      # wave strength
    wave = math.sin(2 * math.pi * 1.4 * tw)
    bob = math.sin(2 * math.pi * 2.8 * tw)
    q = pose(FL_hip=22, BR_hip=22, BL_hip=-8, BL_knee=18) * k_in
    q[K("FR")] = (72 + 10 * bob * env) * D2R * lift
    q[H("FR")] = (10 * lift + 26 * wave * env) * D2R
    return q

def gait_dance(t):
    """Sways left/right (one side squats), bounces every beat and wiggles the hips. 120 bpm."""
    beat = 2.0
    sway = math.sin(math.pi * beat * t)
    bob = 12 * (0.5 - 0.5 * math.cos(2 * math.pi * beat * t))
    right = 35 * max(0.0, sway)
    left = 35 * max(0.0, -sway)
    wig = 14 * math.sin(2 * math.pi * beat * t)
    rock = 10 * math.sin(math.pi * beat * t / 2)                      # slow front/back rock, 1 per 4 beats
    ramp = smooth01(t / 0.8)
    return pose(FR_knee=right + bob + max(rock, 0), BR_knee=right + bob + max(-rock, 0),
                FL_knee=left + bob + max(rock, 0), BL_knee=left + bob + max(-rock, 0),
                FR_hip=wig, FL_hip=wig, BR_hip=-wig, BL_hip=-wig) * ramp

def gait_sit(t):
    """Back corners lower (back knees fold out), front feet step forward -> nose up."""
    k = smooth01(t / 1.0)
    return pose(BR_knee=65, BL_knee=65, FR_hip=15, FL_hip=15) * k

def gait_nap(t):
    """All knees fold out -> body lies down on the floor."""
    k = smooth01(t / 1.5)
    return pose(FR_knee=85, FL_knee=85, BR_knee=85, BL_knee=85) * k

def gait_float(t):
    """Slow wave around the body, like floating on water: each corner rises and sinks in turn."""
    ramp = smooth01(t / 1.0)
    w = 2 * math.pi * 0.5 * t
    q = np.zeros(N)
    for i, k in enumerate(("FR", "BR", "BL", "FL")):        # wave travels around the body
        q[K(k)] = (22 + 18 * math.sin(w - i * math.pi / 2)) * D2R * ramp
        q[H(k)] = 8 * math.sin(w - i * math.pi / 2 + math.pi / 2) * D2R * ramp
    return q

def gait_pushup(t):
    """Front corners dip and rise (push-ups), 1 per second."""
    ramp = smooth01(t / 0.6)
    dip = 55 * (0.5 - 0.5 * math.cos(2 * math.pi * 1.0 * t))
    return pose(FR_knee=dip, FL_knee=dip, FR_hip=10, FL_hip=10) * ramp

def gait_bow(t):
    """Front lowers and feet reach forward, then holds the bow."""
    k = smooth01(t / 1.2)
    return pose(FR_knee=60, FL_knee=60, FR_hip=25, FL_hip=25, BR_hip=-10, BL_hip=-10) * k

def gait_wiggle(t):
    """Fast hip shimmy in place (all hips swing together, diagonal knees tap)."""
    ramp = smooth01(t / 0.5)
    w = 2 * math.pi * 2.5 * t
    h = 18 * math.sin(w)
    tap = 15 * max(0.0, math.sin(2 * w))
    return pose(FR_hip=h, FL_hip=-h, BR_hip=h, BL_hip=-h, FR_knee=tap, BL_knee=tap) * ramp

def gait_stretch(t):
    """Front feet reach forward, back feet back, rear lowers - then slow breathing."""
    k = smooth01(t / 1.5)
    br = 6 * math.sin(2 * math.pi * 0.4 * max(t - 1.5, 0))
    return pose(FR_hip=30, FL_hip=30, BR_hip=-30, BL_hip=-30, BR_knee=45 + br, BL_knee=45 + br,
                FR_knee=5 + br, FL_knee=5 + br) * k

# X stance: front feet angled 25 deg forward, back feet 25 deg back, added to EVERY move.
# With all legs straight out sideways the front and back feet on one side are only ~19 mm apart and
# collide during walk/turn/dance/hi (checked with the real CAD meshes, tools in README). Splayed,
# the gap is ~53 mm and no move makes them touch. Max hip angle stays inside +-60 deg (wires).
HIP_SPLAY_DEG = 25.0
SPLAY = pose(FR_hip=HIP_SPLAY_DEG, FL_hip=HIP_SPLAY_DEG, BR_hip=-HIP_SPLAY_DEG, BL_hip=-HIP_SPLAY_DEG)

def make_moves(speed=1.0):
    return {name: (lambda f: (lambda t: f(t) + SPLAY))(f) for name, f in _raw_moves(speed).items()}

def _raw_moves(speed=1.0):
    s = speed
    return {
        "stand":   gait_stand,
        "walk":    lambda t: gait_walk(t * s, WALK, +1),
        "back":    lambda t: gait_walk(t * s, WALK, -1),
        "left":    lambda t: gait_walk(t * s, TURN, +1, side=(1.0, -1.0)),
        "right":   lambda t: gait_walk(t * s, TURN, +1, side=(-1.0, 1.0)),
        "hi":      gait_hi,
        "dance":   lambda t: gait_dance(t * s),
        "sit":     gait_sit,
        "nap":     gait_nap,
        "float":   lambda t: gait_float(t * s),
        "pushup":  lambda t: gait_pushup(t * s),
        "bow":     gait_bow,
        "wiggle":  lambda t: gait_wiggle(t * s),
        "stretch": gait_stretch,
    }

# frames exported for each move (seconds) and whether the ESP32 loops it
EXPORT = {"stand": (0.04, False), "walk": (None, True), "back": (None, True), "left": (None, True), "right": (None, True),
          "hi": (4.8, False), "dance": (2.0, True), "sit": (1.2, False), "nap": (1.7, False),
          "float": (2.0, True), "pushup": (1.0, True), "bow": (1.4, False), "wiggle": (0.8, True),
          "stretch": (4.0, False)}

class MovePlayer:
    """Plays a move and eases in from the previous pose so legs never snap.
    The ESP32 firmware does the same blend (BLEND_MS)."""
    BLEND_S = 0.4

    def __init__(self):
        self.pose = np.zeros(N)
        self.start_pose = np.zeros(N)
        self.fn = gait_stand
        self.t0 = 0.0

    def set(self, fn, now):
        self.start_pose = self.pose.copy(); self.fn = fn; self.t0 = now

    def __call__(self, now):
        t = now - self.t0
        target = self.fn(t)
        if t < self.BLEND_S:
            target = self.start_pose + (target - self.start_pose) * smooth01(t / self.BLEND_S)
        self.pose = target
        return target

# ------------------------------------------------------------------ simulation core
class Robot:
    def __init__(self, pid: ServoPID | None = None):
        self.m = mujoco.MjModel.from_xml_path(MODEL)
        self.d = mujoco.MjData(self.m)
        self.pid = pid or ServoPID()
        jid = [mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_JOINT, j) for j in JOINTS]
        self.qadr = [self.m.jnt_qposadr[j] for j in jid]
        self.vadr = [self.m.jnt_dofadr[j] for j in jid]
        self.act = [mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_ACTUATOR, "m_" + j) for j in JOINTS]
        self.reset()

    def reset(self):
        mujoco.mj_resetDataKeyframe(self.m, self.d, 0)
        mujoco.mj_forward(self.m, self.d)
        self.pid.reset(self.q())
        self.peak_tau = 0.0

    def q(self):  return self.d.qpos[self.qadr].copy()
    def qd(self): return self.d.qvel[self.vadr].copy()

    def step(self, goal):
        tau = self.pid.step(np.asarray(goal, float), self.q(), self.qd(), self.m.opt.timestep)
        self.d.ctrl[self.act] = tau
        self.peak_tau = max(self.peak_tau, float(np.max(np.abs(tau))))
        mujoco.mj_step(self.m, self.d)

    def pos(self):  return self.d.qpos[0:3].copy()
    def _R(self):
        R = np.zeros(9); mujoco.mju_quat2Mat(R, self.d.qpos[3:7]); return R.reshape(3, 3)
    def tilt(self):
        return math.acos(max(-1.0, min(1.0, self._R()[2, 2])))
    def yaw(self):
        R = self._R()
        return math.atan2(-R[0, 1], R[1, 1])          # heading of the body +Y (front) axis, + = turned left
    def body_height(self):
        return self.d.xipos[1][2]                     # height of the body centre of mass

def run_headless(move, seconds, speed=1.0, settle=0.5, verbose=True, robot=None):
    r = robot or Robot()
    moves = make_moves(speed)
    dt = r.m.opt.timestep
    for _ in range(int(settle / dt)):
        r.step(np.zeros(N))
    p0 = r.pos(); y_prev = r.yaw(); turned = 0.0
    r.peak_tau = 0.0; max_tilt = 0.0; fell = False; zmin = 9.0
    player = MovePlayer(); player.set(moves[move], r.d.time)
    for k in range(int(seconds / dt)):
        r.step(player(r.d.time))
        if k % 20 == 0:
            y = r.yaw(); turned += (y - y_prev + math.pi) % (2 * math.pi) - math.pi; y_prev = y
            max_tilt = max(max_tilt, r.tilt()); zmin = min(zmin, r.body_height())
            fell |= r.tilt() > 1.2
    p1 = r.pos()
    res = dict(move=move, forward_mm=(p1[1] - p0[1]) * 1000, side_mm=(p1[0] - p0[0]) * 1000,
               turn_deg=math.degrees(turned), max_tilt_deg=math.degrees(max_tilt),
               min_com_mm=zmin * 1000, peak_torque=r.peak_tau, fell=fell)
    if verbose:
        print(f"{move:8s} {seconds:.1f}s  forward {res['forward_mm']:+7.1f} mm  side {res['side_mm']:+6.1f} mm  "
              f"turn {res['turn_deg']:+6.1f} deg  max tilt {res['max_tilt_deg']:5.1f} deg  "
              f"lowest COM {res['min_com_mm']:5.1f} mm  peak torque {res['peak_torque']:.3f} N*m"
              f"{'  ** FELL **' if fell else ''}")
    return res

def render(move, seconds, out_dir, frames=6, speed=1.0):
    os.makedirs(out_dir, exist_ok=True)
    r = Robot(); moves = make_moves(speed); dt = r.m.opt.timestep
    renderer = mujoco.Renderer(r.m, height=480, width=640)
    cam = mujoco.MjvCamera(); cam.distance, cam.elevation, cam.azimuth = 0.40, -18, 125
    for _ in range(int(0.5 / dt)):
        r.step(np.zeros(N))
    player = MovePlayer(); player.set(moves[move], r.d.time)
    n = int(seconds / dt); shots = set(int(n * (i + 1) / frames) - 1 for i in range(frames)); imgs = []
    for k in range(n):
        r.step(player(r.d.time))
        if k in shots:
            cam.lookat[:] = r.pos() + np.array([0, 0, 0.05])
            renderer.update_scene(r.d, camera=cam); imgs.append(renderer.render().copy())
    strip = np.concatenate([np.concatenate(imgs[:3], axis=1), np.concatenate(imgs[3:6], axis=1)], axis=0)
    path = os.path.join(out_dir, f"{move}.png"); _save_png(path, strip); print("saved", path)
    return path

def _save_png(path, rgb):
    import zlib, struct
    h, w, _ = rgb.shape
    raw = b"".join(b"\x00" + rgb[y].tobytes() for y in range(h))
    def chunk(t, data): return struct.pack(">I", len(data)) + t + data + struct.pack(">I", zlib.crc32(t + data) & 0xffffffff)
    open(path, "wb").write(b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", struct.pack(">IIBBBBB", w, h, 8, 2, 0, 0, 0))
                           + chunk(b"IDAT", zlib.compress(raw, 6)) + chunk(b"IEND", b""))

# ------------------------------------------------------------------ Arduino export
# Real servos: 90 deg = sim angle 0 (hip: leg straight out, knee: foot straight down).
# Sign = which way the real servo turns for + in the sim (servo angle grows counter-clockwise
# when you look at the shaft). Hip shafts point up; knee shafts point forward on the front legs and
# backward on the back legs. Flip a sign here (and in servo_center.ino) if a joint moves the wrong way.
SERVO_SIGN = {"hip_FR": +1, "knee_FR": -1, "hip_FL": -1, "knee_FL": +1,
              "hip_BR": +1, "knee_BR": +1, "hip_BL": -1, "knee_BL": -1}

# Wiring of the real robot: PCA9685 channel -> joint. Channel i of every row in gaits.h drives CH_ORDER[i].
CH_ORDER = ["hip_FL", "knee_FL", "hip_FR", "knee_FR", "hip_BL", "knee_BL", "hip_BR", "knee_BR"]

def export_arduino(paths=None, hz=50):
    paths = paths or [os.path.join(HERE, "gaits.h"), os.path.join(HERE, "firmware", "robot_player", "gaits.h")]
    moves = make_moves(1.0)
    lines = ["// Generated by spider_sim.py --export-arduino. Servo degrees, 90 = sim angle 0.",
             "// Row order = PCA9685 channels 0..7: FL hip, FL knee, FR hip, FR knee, BL hip, BL knee, BR hip, BR knee",
             f"#pragma once\n#include <Arduino.h>\n#define GAIT_HZ {hz}\n#define SERVO_COUNT 8\n"]
    for name, (sec, loop) in EXPORT.items():
        if sec is None:
            sec = 1.0 / (WALK.freq if name in ("walk", "back") else TURN.freq)
        n = max(2, int(round(sec * hz)))
        rows, clipped = [], 0
        for k in range(n):
            a = np.degrees(moves[name](k / hz))
            vals = []
            for j in CH_ORDER:
                v = int(round(90 + SERVO_SIGN[j] * a[JOINTS.index(j)]))
                if v < 0 or v > 180:
                    clipped += 1; v = min(180, max(0, v))
                vals.append(str(v))
            rows.append("{" + ",".join(vals) + "}")
        if clipped:
            print(f"WARNING: {name} asked for angles outside 0..180 ({clipped} values clipped)")
        lines.append(f"// {name}: {n} frames, loop={'true' if loop else 'false'}")
        lines.append(f"const uint8_t GAIT_{name.upper()}[{n}][SERVO_COUNT] PROGMEM = {{" + ",".join(rows) + "};")
        lines.append(f"const bool GAIT_{name.upper()}_LOOP = {'true' if loop else 'false'};\n")
    text = "\n".join(lines)
    for p in paths:
        os.makedirs(os.path.dirname(p), exist_ok=True)
        open(p, "w").write(text); print("wrote", p)

# ------------------------------------------------------------------ first-test sequence (same order on the real robot)
DEMO = [
    ("Step 1  Stand - all servos at 90",   "stand",   2.5, 1.0),
    ("Step 2  Sit",                         "sit",     3.0, 1.0),
    ("Step 2  Stand",                       "stand",   2.0, 1.0),
    ("Step 2  Nap",                         "nap",     3.5, 1.0),
    ("Step 2  Stand up",                    "stand",   2.5, 1.0),
    ("Step 3  Walk - HALF speed",           "walk",    5.0, 0.5),
    ("Step 3  Walk - FULL speed",           "walk",    5.0, 1.0),
    ("Step 3  Walk back",                   "back",    4.0, 1.0),
    ("Step 4  Turn left",                   "left",    4.0, 1.0),
    ("Step 4  Turn right",                  "right",   4.0, 1.0),
    ("Step 5  Float",                       "float",   5.0, 1.0),
    ("Step 5  Push-ups",                    "pushup",  4.0, 1.0),
    ("Step 5  Bow",                         "bow",     2.5, 1.0),
    ("Step 5  Stretch",                     "stretch", 4.0, 1.0),
    ("Step 5  Wiggle",                      "wiggle",  3.0, 1.0),
    ("Step 5  Dance",                       "dance",   6.0, 1.0),
    ("Step 5  Stand",                       "stand",   1.5, 1.0),
    ("Step 6  Hi (heaviest move, last)",    "hi",      4.5, 1.0),
    ("Done   Stand",                        "stand",   3.0, 1.0),
]

# ------------------------------------------------------------------ interactive viewer
KEYS = {"1": "walk", "2": "back", "3": "left", "4": "right", "5": "hi", "6": "dance", "7": "sit",
        "8": "nap", "9": "float", "Q": "pushup", "W": "bow", "E": "wiggle", "T": "stretch", "0": "stand"}

def run_viewer(demo=False):
    import mujoco.viewer
    r = Robot(); player = MovePlayer()
    st = {"move": "stand", "speed": 1.0, "reset": False, "demo": demo, "demo_i": -1, "demo_t0": 0.0, "speed_changed": False}

    def on_key(key):
        ch = chr(key) if 0 <= key < 256 else ""
        if ch == "D":
            st.update(demo=True, demo_i=-1); r.reset(); player.__init__(); print("demo: start"); return
        if ch in KEYS:
            st.update(demo=False, move=KEYS[ch]); player.set(make_moves(st["speed"])[st["move"]], r.d.time)
            print("move:", st["move"])
        elif ch in ("=", "+") or key == 334:
            st["speed"] = min(st["speed"] * 1.2, 2.5); st["speed_changed"] = True; print(f"speed x{st['speed']:.2f}")
        elif ch == "-" or key == 333:
            st["speed"] = max(st["speed"] / 1.2, 0.3); st["speed_changed"] = True; print(f"speed x{st['speed']:.2f}")
        elif ch == "R":
            st["reset"] = True

    print(__doc__)
    with mujoco.viewer.launch_passive(r.m, r.d, key_callback=on_key) as v:
        v.cam.distance, v.cam.elevation, v.cam.azimuth = 0.5, -18, 125
        dt = r.m.opt.timestep
        while v.is_running():
            start = time.perf_counter()
            if st["reset"]:
                r.reset(); player.__init__(); st.update(reset=False, move="stand", demo=False)
            label = f"{st['move']}  speed x{st['speed']:.2f}"
            if st["demo"]:
                i = st["demo_i"]
                if i < 0 or r.d.time - st["demo_t0"] >= DEMO[i][2]:
                    i += 1
                    if i >= len(DEMO):
                        st["demo"] = False; i = len(DEMO) - 1
                    else:
                        st.update(demo_i=i, demo_t0=r.d.time, move=DEMO[i][1], speed=DEMO[i][3])
                        player.set(make_moves(st["speed"])[st["move"]], r.d.time); print(DEMO[i][0])
                label = DEMO[st["demo_i"]][0]
            if st["speed_changed"]:
                player.fn = make_moves(st["speed"])[st["move"]]; st["speed_changed"] = False
            for _ in range(int(0.01 / dt)):
                r.step(player(r.d.time))
            try:
                v.set_texts((None, None, label, "D demo  1-9 Q W E T moves  0 stand  +/- speed  R reset"))
            except Exception:
                pass
            v.cam.lookat[:] = r.pos() + np.array([0, 0, 0.05])
            v.sync()
            time.sleep(max(0.0, 0.01 - (time.perf_counter() - start)))

if __name__ == "__main__":
    ap = argparse.ArgumentParser(description="Spider robot MuJoCo sim")
    ap.add_argument("--test", help="headless test a move (or 'all')")
    ap.add_argument("--render", help="render a move to PNG (or 'all')")
    ap.add_argument("--seconds", type=float, default=4.0)
    ap.add_argument("--speed", type=float, default=1.0)
    ap.add_argument("--out", default=os.path.join(HERE, "renders"))
    ap.add_argument("--export-arduino", action="store_true")
    ap.add_argument("--demo", action="store_true")
    a = ap.parse_args()
    names = list(make_moves().keys())
    if a.test:
        for mv in (names if a.test == "all" else [a.test]):
            run_headless(mv, a.seconds, a.speed)
    elif a.render:
        for mv in (names if a.render == "all" else [a.render]):
            render(mv, a.seconds, a.out, speed=a.speed)
    elif a.export_arduino:
        export_arduino()
    else:
        run_viewer(demo=a.demo)
