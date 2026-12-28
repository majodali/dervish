"""Stands the robot still for 3 s and prints where it settles, to compare with research/stand.ts (Rapier).

  training/.venv/bin/python training/stand.py [--rapier] [--flex]

--flex: the drafted arms and shin give, in both.
"""
import json
import os
import subprocess
import sys
from pathlib import Path

import mujoco
import numpy as np

from dervish.robot import Robot, load

flex = "--flex" in sys.argv
model, meta = load("up-the-stairs-flex" if flex else "up-the-stairs")
data = mujoco.MjData(model)
robot = Robot(model, meta)
still = np.zeros((meta["legs"], 5))
steps = int(round(3 / model.opt.timestep))
z = []
for i in range(steps):
    robot.drive(data, still)
    mujoco.mj_step(model, data)
    z.append(data.xpos[robot.hub][2])
late = z[-int(1 / model.opt.timestep):]
wheels = [data.xpos[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, f"wheel{k}")] for k in range(meta["legs"])]
mine = {
    "hub": data.xpos[robot.hub].tolist(),
    "axles": [w.tolist() for w in wheels],
    "slides": robot.joints(data)[:, 2].tolist(),
    "pressing": robot.pressing(data).tolist(),
    "wobble": max(late) - min(late),
}
theirs = json.loads(subprocess.run(["node", "node_modules/.cache/stand.mjs"], cwd=Path(__file__).resolve().parent.parent, capture_output=True, text=True, check=True, env=os.environ | ({"FLEX": "draft"} if flex else {})).stdout) if "--rapier" in sys.argv else None
for name, got in [("MuJoCo", mine)] + ([("Rapier", theirs)] if theirs else []):
    print(f"{name:7s} hub {np.round(np.array(got['hub']) * 1000, 2)} mm, wobble in the last second {got['wobble'] * 1000:.3f} mm")
    print(f"        wheels press {np.round(got['pressing'], 1)} N (weight {meta['totalMass'] * 9.81:.1f} N), slides {np.round(np.array(got['slides']) * 1000, 2)} mm")
if theirs:
    diff = np.array(mine["axles"]) - np.array(theirs["axles"])
    print("axles differ by", np.round(diff * 1000, 2).tolist(), "mm")
