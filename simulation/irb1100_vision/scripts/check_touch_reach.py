#!/usr/bin/env python3
"""(helper) Can the spike in the gripper's fingers reach the table touch pin?   (no ROS needed: pip install xacro numpy scipy)

  python3 scripts/check_touch_reach.py

Plan cell with the pin in the jaws (cell:=plan pin:=true). Solves IK so pin_tip sits 1 mm above the table pin's tip
(-0.40, 0.14, table + 0.20), once pointing straight down and from 4 sides tilted 30 deg, like ABB's 4-point TCP method.
Result with the spike finger (tip 80 mm past the jaw tips, on the gripper axis): all five reachable, but the outer side needs joint 5 at 115 deg,
past the camera-box clearance (about 100 deg), so use down + robot, back and front sides.
"""
import math, os, sys, types, xml.etree.ElementTree as ET
import numpy as np
from scipy.optimize import least_squares

PKG = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
m_pkg = types.ModuleType("ament_index_python.packages"); m_pkg.get_package_share_directory = lambda n: PKG
m_top = types.ModuleType("ament_index_python"); m_top.packages = m_pkg
sys.modules["ament_index_python"] = m_top; sys.modules["ament_index_python.packages"] = m_pkg
import xacro  # noqa: E402

LIM = {"joint_1": (-230, 230), "joint_2": (-115, 113), "joint_3": (-205, 55),
       "joint_4": (-230, 230), "joint_5": (-125, 120), "joint_6": (-400, 400)}   # ABB IRB 1100, deg
root = ET.fromstring(xacro.process_file(os.path.join(PKG, "urdf", "workcell.urdf.xacro"),
                     mappings={"controllers_yaml": "/x", "cell": "plan", "pin": "true"}).toxml())

def rot(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy*cp, cy*sp*sr-sy*cr, cy*sp*cr+sy*sr], [sy*cp, sy*sp*sr+cy*cr, sy*sp*cr-cy*sr], [-sp, cp*sr, cp*cr]])

joints = {}
for j in root.findall("joint"):
    o = j.find("origin")
    xyz = [float(v) for v in (o.get("xyz", "0 0 0") if o is not None else "0 0 0").split()]
    rp = [float(v) for v in (o.get("rpy", "0 0 0") if o is not None else "0 0 0").split()]
    T = np.eye(4); T[:3, :3] = rot(*rp); T[:3, 3] = xyz
    ax = j.find("axis")
    joints[j.get("name")] = (j.find("parent").get("link"), j.find("child").get("link"), T,
                             np.array([float(v) for v in ax.get("xyz").split()]) if ax is not None else None)
parent_joint = {c: n for n, (_, c, _, _) in joints.items()}

def fk(q, link):
    n = parent_joint.get(link)
    if n is None: return np.eye(4)
    p, _, T, axis = joints[n]; M = fk(q, p) @ T
    if n in q:
        a = axis / np.linalg.norm(axis); K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
        Rt = np.eye(4); Rt[:3, :3] = np.eye(3) + math.sin(q[n])*K + (1-math.cos(q[n]))*K@K; M = M @ Rt
    return M

NAMES = list(LIM); LO = np.radians([v[0] for v in LIM.values()]); HI = np.radians([v[1] for v in LIM.values()])
TIP = np.array([-0.40, 0.14, 0.75 + 0.20 + 0.001])
n_ok = 0
# where the gripper body sits around the table pin (the pin leans away from it): robot side = +x, back = +y, outer (table edge) = -x, front = -y
for name, tilt, az in [("straight down", 0, 0), ("30 deg, robot side", 30, 0), ("30 deg, back side", 30, 90),
                       ("30 deg, outer side", 30, 180), ("30 deg, front side", 30, 270)]:
    t, a = math.radians(tilt), math.radians(az)
    want = -np.array([math.sin(t)*math.cos(a), math.sin(t)*math.sin(a), math.cos(t)])   # pin axis, pointing at the tip
    def res(x):
        T = fk(dict(zip(NAMES, x)), "pin_tip")
        return np.concatenate([T[:3, 3] - TIP, 0.3 * (T[:3, 2] - want)])
    best = None
    for i in range(40):
        s = np.clip(np.radians([90, 20, 20, 0, 50, 0]) + np.random.default_rng(i).normal(0, 0.6, 6), LO, HI)
        r = least_squares(res, s, bounds=(LO, HI))
        T = fk(dict(zip(NAMES, r.x)), "pin_tip")
        err = np.linalg.norm(T[:3, 3] - TIP); ang = math.degrees(math.acos(np.clip(T[:3, 2] @ want, -1, 1)))
        if best is None or err + ang / 1000 < best[0] + best[1] / 1000: best = (err, ang, r.x)
    ok = best[0] < 1e-3 and best[1] < 1
    n_ok += ok
    print(f"{name:20s} {'reachable' if ok else 'NOT reachable'}: tip error {best[0]*1000:.1f} mm, angle error {best[1]:.1f} deg, q(deg)={np.degrees(best[2]).round(1)}")
sys.exit(0 if n_ok >= 4 else 1)   # the 4-point method needs 4 orientations
