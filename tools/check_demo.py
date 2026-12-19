"""Run the DEMO sequence headless (with the same smooth transitions as the ESP32) and report each step.
uv run tools/check_demo.py"""
import math, os, sys
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import numpy as np
import spider_sim as s

r = s.Robot(); dt = r.m.opt.timestep
player = s.MovePlayer()
fell_any = False
for label, move, secs, speed in s.DEMO:
    player.set(s.make_moves(speed)[move], r.d.time)
    p0 = r.pos(); r.peak_tau = 0.0; tilt = 0.0
    for k in range(int(secs / dt)):
        r.step(player(r.d.time))
        if k % 50 == 0:
            tilt = max(tilt, r.tilt())
    fell = tilt > 1.2; fell_any |= fell
    p1 = r.pos()
    print(f"{label:40s} moved {np.linalg.norm((p1 - p0)[:2]) * 1000:6.1f} mm  max tilt {math.degrees(tilt):5.1f} deg  "
          f"peak torque {r.peak_tau:.3f}{'  ** FELL **' if fell else ''}")
print("RESULT:", "FELL somewhere" if fell_any else "whole sequence OK, never fell")
