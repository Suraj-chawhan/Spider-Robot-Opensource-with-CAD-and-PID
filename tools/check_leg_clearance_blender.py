"""Leg clearance check with the REAL printed meshes - run inside Blender with sprider robot 2.blend open.

The MuJoCo model only collides the toes with the floor (legs vs body/legs are excluded for speed), so
it cannot see two legs hitting each other. This script poses the CAD meshes at every frame of every
move and reports any overlap: leg vs body, leg vs its own foot, front vs back leg on each side.

1) dump the trajectories:   uv run tools/dump_trajectories.py        (writes renders/trajectories.json)
2) Blender > Scripting > open this file > Run Script   (or paste it into the Blender MCP)
Expected output: every move "OK - no contact" and the smallest front/back foot gap in mm.
"""
import json, os
import numpy as np
import bpy
from mathutils import Vector, Matrix
from mathutils.bvhtree import BVHTree

SIM = r"D:\HARDWARE_PROJECTS\Spider Robot\Spider robot sim"
G = json.load(open(os.path.join(SIM, "geometry_from_cad.json")))
TR = json.load(open(os.path.join(SIM, "renders", "trajectories.json")))
LEGS = ("FR", "FL", "BR", "BL"); J = TR["joints"]; ob = bpy.data.objects

def mesh_arrays(objs):
    V, P, off = [], [], 0
    for o in objs:
        me, mw = o.data, o.matrix_world
        V += [tuple(mw @ v.co) for v in me.vertices]
        P += [[i + off for i in p.vertices] for p in me.polygons]; off += len(me.vertices)
    return np.array(V), P

FV, FP = mesh_arrays([ob[n] for n in ["Body", "Battery_Box", "Electronics_Tray", "Top_Cover"]
                      + ["Servo_Hip_" + k for k in LEGS]])
FIX = BVHTree.FromPolygons([tuple(v) for v in FV], FP)
parts = {k: dict(fem=mesh_arrays([ob["Femur_" + k]]),
                 femh=mesh_arrays([ob["Femur_" + k], ob[f"Servo_Hip_{k}_Horn"], ob[f"Servo_Knee_{k}_Horn"]]),
                 foot=mesh_arrays([ob["Foot_" + k], ob["Servo_Knee_" + k]])) for k in LEGS}

def rot(axis, ang, p):
    R = np.array(Matrix.Rotation(ang, 3, Vector(axis))); p = np.array(p); return R, p - R @ p

def leg_tf(k, a, b):          # same joint axes and signs as spider.xml
    right = k.endswith("R"); g = G["legs"][k]
    Rh, th = rot((0, 0, 1) if right else (0, 0, -1), a, np.array(g["hip_pos"]) * 1000)
    Rk, tk = rot((0, -1, 0) if right else (0, 1, 0), b, np.array(g["knee_pos"]) * 1000)
    return (Rh, th), (Rh @ Rk, Rh @ tk + th)

def bvh(arr, tf):
    V, P = arr; R, t = tf; W = V @ R.T + t
    return BVHTree.FromPolygons([tuple(v) for v in W], P)

pairs = [("FL", "BL"), ("FR", "BR"), ("FL", "FR")]
for mv, frames in TR["moves"].items():
    hits, gap = {}, 9e9
    for fi, q in enumerate(frames[::2]):
        T = {k: leg_tf(k, q[J.index("hip_" + k)], q[J.index("knee_" + k)]) for k in LEGS}
        B = {k: (bvh(parts[k]["femh"], T[k][0]), bvh(parts[k]["foot"], T[k][1])) for k in LEGS}
        for k in LEGS:
            fem = bvh(parts[k]["fem"], T[k][0])
            if fem.overlap(FIX): hits.setdefault(f"femur_{k} vs body", fi)
            if B[k][1].overlap(FIX): hits.setdefault(f"foot_{k} vs body", fi)
            if fem.overlap(B[k][1]): hits.setdefault(f"femur_{k} vs own foot", fi)
        for a_, b_ in pairs:
            for ia, na in enumerate(("femur", "foot")):
                for ib, nb in enumerate(("femur", "foot")):
                    if B[a_][ia].overlap(B[b_][ib]): hits.setdefault(f"{na}_{a_} vs {nb}_{b_}", fi)
        if fi % 3 == 0:
            V, _ = parts["FL"]["foot"]; R, t = T["FL"][1]; W = V @ R.T + t; tb = B["BL"][1]
            gap = min(gap, min(tb.find_nearest(Vector(w))[3] for w in W[::7]))
    print(f"{mv:8s}", "OK - no contact" if not hits else hits, f"| min FL-BL foot gap {gap:.1f} mm")
