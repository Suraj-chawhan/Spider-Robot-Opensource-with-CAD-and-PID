"""Write the commanded joint angles of every move (50 Hz) to renders/trajectories.json,
for tools/check_leg_clearance_blender.py.   uv run tools/dump_trajectories.py"""
import json, os, sys
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import numpy as np
import spider_sim as s

mv = s.make_moves(1.0); out = {}
cycle = {"walk": 1 / s.WALK.freq, "back": 1 / s.WALK.freq, "left": 1 / s.TURN.freq, "right": 1 / s.TURN.freq}
for name, f in mv.items():
    T = cycle.get(name, (s.EXPORT.get(name, (2.0, 0))[0] or 2.0) + 1.5)
    out[name] = [list(map(float, f(t))) for t in np.arange(0, T, 0.02)]
os.makedirs(os.path.join(s.HERE, "renders"), exist_ok=True)
path = os.path.join(s.HERE, "renders", "trajectories.json")
json.dump(dict(joints=s.JOINTS, moves=out), open(path, "w"))
print("wrote", path, {k: len(v) for k, v in out.items()})
