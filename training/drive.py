"""Drives the MuJoCo robot with the rule-based driver (research/bridge.ts), to see whether it fares as it does in Rapier.

  training/.venv/bin/python training/drive.py "Up the stairs" [--shove at,angle,size,turn] [--quiet]

Senses are measured as physics-sim.ts measures them, and the motors driven as it drives them (dervish/robot.py).
Environment: SENSE, STEADY, SMOOTH and RATE are passed on to the driver.
"""
import argparse
import json
import math
import re
import subprocess
from pathlib import Path

import mujoco
import numpy as np

from dervish.robot import Robot, load

ROOT = Path(__file__).resolve().parent.parent


def slug(name: str) -> str:
    return re.sub(r"^-|-$", "", re.sub(r"[^a-z0-9]+", "-", name.lower()))


def wrap(a: float) -> float:
    return (a + math.pi) % (2 * math.pi) - math.pi


class Measure:
    """What physics-sim.ts's measure() reads from the hub, with yaw kept continuous."""

    def __init__(self, model, robot: Robot, start_yaw: float):
        self.model, self.robot, self.start = model, robot, start_yaw
        self.yaw = start_yaw

    def body(self, data):
        r = data.xmat[self.robot.hub].reshape(3, 3)
        x, y, z = r[:, 0], r[:, 1], r[:, 2]
        c, t = math.cos(self.start), math.sin(self.start)
        ahead, left = x * c + y * t, -x * t + y * c
        self.yaw = self.yaw + wrap(math.atan2(ahead[1], ahead[0]) - self.yaw)
        return {"p": data.xpos[self.robot.hub].tolist(), "yaw": self.yaw,
                "pitch": math.asin(max(-1, min(1, -ahead[2]))), "roll": math.atan2(left[2], z[2])}

    def motion(self, data):
        v = np.zeros(6)
        mujoco.mj_objectVelocity(self.model, data, mujoco.mjtObj.mjOBJ_BODY, self.robot.hub, v, 0)
        return [v[3], v[4], v[0 + 2]], [v[0], v[1]]


def drive(name: str, shove=None, quiet=False, rate=120, limit=45.0):
    model, meta = load(slug(name))
    data = mujoco.MjData(model)
    robot = Robot(model, meta)
    start = meta["starts"][slug(name)]
    measure = Measure(model, robot, start["body"]["yaw"])
    env_rate = rate
    bridge = subprocess.Popen(["node", "node_modules/.cache/bridge.mjs", name], cwd=ROOT, stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True, bufsize=1)
    ticks = int(round(1 / rate / model.opt.timestep))
    total = meta["totalMass"]
    m = meta["mass"]
    pushed, shoving = False, 0
    touching = [True] * meta["legs"]
    pressing = np.zeros(meta["legs"])
    t, s, finished, fallen, doing = 0.0, 0.0, False, False, ""
    names = ["yaw", "elbow", "slide", "steer", "drive"]
    next_print = 0.0
    while t < limit and not finished and not fallen:
        body = measure.body(data)
        velocity, tipping = measure.motion(data)
        legs = [dict(zip(names[:4], robot.joints(data)[k, :4].tolist())) | {"hip": 0, "knee": 0} for k in range(meta["legs"])]
        senses = {"body": body, "legs": legs, "touching": touching, "velocity": velocity, "tipping": tipping}
        bridge.stdin.write(json.dumps({"senses": senses, "pressing": pressing.tolist()}) + "\n")
        reply = json.loads(bridge.stdout.readline())
        s, finished, doing = reply["s"], reply["finished"], reply["doing"]
        c = reply["commands"]
        speeds = np.array([[leg[n] for n in names] for leg in c])
        effort = np.array([[leg["effort"].get(n, 0) for n in names] for leg in c])
        if shove and not pushed and s >= shove[0]:
            pushed, shoving = True, int(round(0.05 / model.opt.timestep))
            at, angle, size, turn = shove
            force = [size * math.cos(angle) * total / 0.05, size * math.sin(angle) * total / 0.05]
            torque = turn * m["hub"] * meta.get("hubRadius", 0.095) ** 2 / 2 / 0.05
        pressing[:] = 0
        for _ in range(ticks):
            if shoving > 0:
                data.xfrc_applied[robot.hub] = [force[0], force[1], 0, 0, 0, torque]
                shoving -= 1
            else:
                data.xfrc_applied[robot.hub] = 0
            robot.drive(data, speeds, effort)
            mujoco.mj_step(model, data)
            pressing += robot.pressing(data) / ticks
        touching = [bool(p > 1) for p in pressing]
        t += 1 / rate
        fallen = max(abs(body["pitch"]), abs(body["roll"])) > 0.6
        if not quiet and t >= next_print:
            next_print += 1
            print(f"{t:5.1f} s  along {s:.2f} of {reply['length']:.2f}  tilt {math.degrees(body['pitch']):5.1f} {math.degrees(body['roll']):5.1f}  touch {''.join(str(int(x)) for x in touching)}  {doing}")
    bridge.stdin.close()
    bridge.wait()
    outcome = "ARRIVED" if finished else "FELL" if fallen else "STUCK"
    return outcome, t, s


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("course")
    ap.add_argument("--shove", help="at,angle,size,turn as in research/shoves.ts")
    ap.add_argument("--quiet", action="store_true")
    a = ap.parse_args()
    shove = [float(x) for x in a.shove.split(",")] if a.shove else None
    outcome, t, s = drive(a.course, shove, a.quiet)
    print(f"{outcome} at {t:.2f} s, {s:.2f} along")
