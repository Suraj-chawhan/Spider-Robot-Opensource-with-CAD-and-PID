"""Train (optimise) the walk and turn gaits in MuJoCo with the cross-entropy method (CEM).

uv run tools/train_gait.py                     # walk + turn, default budget (~3-5 min)
uv run tools/train_gait.py --only walk --iters 12 --pop 24

Each candidate gait runs for a few seconds in the simulator with the same PID servo model that the
viewer uses. Reward:
    walk  = forward distance  - sideways drift - heading drift - tilt - servo saturation, fall = -1000
    turn  = degrees turned    - distance wandered - tilt - servo saturation,              fall = -1000
The best gaits are written to trained_gaits.json. spider_sim.py loads that file automatically, so
`uv run spider_sim.py --export-arduino` then puts the trained gaits into gaits.h for the ESP32.
"""
import argparse, json, math, os, sys, time
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import numpy as np
import spider_sim as s

# Servos pinned at stall torque for long = hot MG90S and a booster overload on the real robot.
# Allow up to 15 % of the time at the limit, then penalise hard.
SAT_PENALTY = 400.0

# search space: name, low, high
SPACE = [("freq", 0.6, 2.2), ("hip_amp_deg", 10, 28), ("knee_lift_deg", 15, 60), ("duty", 0.5, 0.75),
         ("knee_stance_deg", -10, 20)]

def to_params(x):
    return {n: float(np.clip(v, lo, hi)) for (n, lo, hi), v in zip(SPACE, x)}

def gait_from(p):
    return s.GaitParams(freq=p["freq"], hip_amp=p["hip_amp_deg"] * s.D2R, knee_lift=p["knee_lift_deg"] * s.D2R,
                        knee_stance=p["knee_stance_deg"] * s.D2R, duty=p["duty"])

def evaluate(p, task, seconds):
    g = gait_from(p)
    r = s.Robot(); dt = r.m.opt.timestep
    for _ in range(int(0.4 / dt)):
        r.step(np.zeros(s.N))
    p0 = r.pos(); y_prev = r.yaw(); turned = 0.0; tilt = 0.0; sat = 0; n = int(seconds / dt)
    side = (1.0, 1.0) if task == "walk" else (1.0, -1.0)
    player = s.MovePlayer(); player.BLEND_S = 0.5
    player.set(lambda t: s.gait_walk(t, g, +1, side) + s.SPLAY, r.d.time)
    for k in range(n):
        r.step(player(r.d.time))
        if k % 20 == 0:
            y = r.yaw(); turned += (y - y_prev + math.pi) % (2 * math.pi) - math.pi; y_prev = y
            tilt = max(tilt, r.tilt())
            sat += int(np.any(np.abs(r.d.ctrl) >= r.pid.torque_max * 0.999))
            if r.tilt() > 1.0:
                return -1000.0, {}
    d = (r.pos() - p0) * 1000
    sat_frac = sat / (n / 20)
    if task == "walk":
        reward = d[1] - 0.8 * abs(d[0]) - 3.0 * abs(math.degrees(turned)) - 150 * max(0.0, tilt - 0.20) - SAT_PENALTY * max(0.0, sat_frac - 0.15)
        info = dict(forward_mm=d[1], side_mm=d[0], turn_deg=math.degrees(turned))
    else:
        reward = math.degrees(turned) - 0.5 * np.hypot(d[0], d[1]) - 150 * max(0.0, tilt - 0.20) - SAT_PENALTY * max(0.0, sat_frac - 0.15)
        info = dict(turn_deg=math.degrees(turned), wander_mm=float(np.hypot(d[0], d[1])))
    info.update(max_tilt_deg=math.degrees(tilt), saturated=round(sat_frac, 2))
    return float(reward), info

def cem(task, iters, pop, elite, seconds, seed):
    rng = np.random.default_rng(seed)
    cur = s.WALK if task == "walk" else s.TURN
    mean = np.array([cur.freq, cur.hip_amp / s.D2R, cur.knee_lift / s.D2R, cur.duty, cur.knee_stance / s.D2R])
    std = np.array([(hi - lo) * 0.25 for _, lo, hi in SPACE])
    best = (evaluate(to_params(mean), task, seconds)[0], to_params(mean))
    print(f"[{task}] start reward {best[0]:+.1f}  {fmt(best[1])}")
    for it in range(iters):
        xs = mean + std * rng.standard_normal((pop, len(SPACE)))
        xs = np.array([[np.clip(v, lo, hi) for (_, lo, hi), v in zip(SPACE, x)] for x in xs])
        scores = np.array([evaluate(to_params(x), task, seconds)[0] for x in xs])
        idx = np.argsort(scores)[::-1][:elite]
        mean = xs[idx].mean(axis=0); std = np.maximum(xs[idx].std(axis=0), [(hi - lo) * 0.02 for _, lo, hi in SPACE])
        if scores[idx[0]] > best[0]:
            best = (float(scores[idx[0]]), to_params(xs[idx[0]]))
        print(f"[{task}] iter {it + 1:2d}/{iters}  best {best[0]:+7.1f}  pop mean {scores.mean():+7.1f}  {fmt(best[1])}")
    return best

def fmt(p): return "  ".join(f"{k} {v:.2f}" for k, v in p.items())

if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--only", choices=["walk", "turn"])
    ap.add_argument("--iters", type=int, default=8)
    ap.add_argument("--pop", type=int, default=16)
    ap.add_argument("--elite", type=int, default=4)
    ap.add_argument("--seconds", type=float, default=3.0)
    ap.add_argument("--seed", type=int, default=1)
    a = ap.parse_args()
    out = json.load(open(s.TRAINED)) if os.path.exists(s.TRAINED) else {}
    t0 = time.time()
    for task in ([a.only] if a.only else ["walk", "turn"]):
        score, p = cem(task, a.iters, a.pop, a.elite, a.seconds, a.seed)
        _, info = evaluate(p, task, 6.0)
        print(f"[{task}] FINAL 6 s check: {info}")
        old = out.get(task)
        if old is not None and old.get("reward_3s", -1e9) >= score:
            print(f"[{task}] kept the previous trained gait (reward {old['reward_3s']:.1f} >= {score:.1f})")
            continue
        out[task] = dict(p, reward_3s=score, check_6s=info)
    json.dump(out, open(s.TRAINED, "w"), indent=1)
    print(f"wrote {s.TRAINED}  ({time.time() - t0:.0f} s).  Next: uv run spider_sim.py --export-arduino")
