"""The robot as MuJoCo sees it: the model written by tools/mjcf.ts, and the motors as physics-sim.ts drives them."""
import json
import os
from pathlib import Path

import mujoco
import numpy as np

MODELS = Path(__file__).resolve().parent.parent / "models"
JOINTS = ("yaw", "elbow", "slide", "steer", "drive")


def load(course: str = "up-the-stairs"):
    """The model for a course, and robot.json."""
    model = mujoco.MjModel.from_xml_path(str(MODELS / f"{course}.xml"))
    # For trying other contact settings: MJ_CONE=elliptic, MJ_SOLREF=0.02, MJ_FRICTION=1.0, MJ_IMPRATIO=10, MJ_TIMESTEP=0.0005.
    if os.environ.get("MJ_CONE"):
        model.opt.cone = mujoco.mjtCone.mjCONE_ELLIPTIC if os.environ["MJ_CONE"] == "elliptic" else mujoco.mjtCone.mjCONE_PYRAMIDAL
    if os.environ.get("MJ_SOLREF"):
        model.geom_solref[:, 0] = float(os.environ["MJ_SOLREF"])
    if os.environ.get("MJ_FRICTION"):
        model.geom_friction[:, 0] = float(os.environ["MJ_FRICTION"])
    if os.environ.get("MJ_IMPRATIO"):
        model.opt.impratio = float(os.environ["MJ_IMPRATIO"])
    if os.environ.get("MJ_CONDIM"):
        model.geom_condim[:] = int(os.environ["MJ_CONDIM"])
    if os.environ.get("MJ_TORSION"):
        model.geom_friction[:, 1] = float(os.environ["MJ_TORSION"])
    if os.environ.get("MJ_TIMESTEP"):
        model.opt.timestep = float(os.environ["MJ_TIMESTEP"])
    meta = json.loads((MODELS / "robot.json").read_text())
    return model, meta


class Robot:
    """Reads joints as LegJoints do, and turns commanded speeds into motor efforts as physics-sim.ts does.

    The motor law, for each joint: the target moves at the commanded speed but never runs more than `ahead` from where the
    joint is; effort = feed-forward + onSpeed * (speed wanted - speed) + onPosition * (target - position), within the motor's strength.
    The "- onSpeed * speed" part is done by the model's actuators (mjcf.ts), which MuJoCo integrates implicitly: done here, once a
    step, it is unstable.
    """

    def __init__(self, model: mujoco.MjModel, meta: dict):
        self.model, self.meta = model, meta
        legs = meta["legs"]
        jid = lambda name: mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name)
        self.qadr = np.array([[model.jnt_qposadr[jid(f"{n}{k}")] for n in JOINTS] for k in range(legs)])
        self.vadr = np.array([[model.jnt_dofadr[jid(f"{n}{k}")] for n in JOINTS] for k in range(legs)])
        self.act = np.array([[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, f"{n}{k}") for n in JOINTS] for k in range(legs)])
        self.on_speed = np.array([meta["hold"][n][0] for n in JOINTS])
        self.on_position = np.array([meta["hold"][n][1] for n in JOINTS])
        self.strength = np.array([meta["strength"][n] for n in JOINTS])
        self.ahead = np.array([meta["ahead"][n] for n in JOINTS])
        r = meta["wheelRadius"]
        self.fastest = np.array([meta["speeds"][n] for n in JOINTS[:4]] + [meta["speeds"]["drive"] / r])
        self.radius = r
        self.targets = None
        tyre = lambda k: mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, f"tyre{k}")
        self.tyres = [tyre(k) for k in range(legs)]
        self.hub = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "hub")
        # A -flex model: arms and shin that give (dervish/flex.py).
        self.springs = None
        if mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "drop0") >= 0:
            from dervish.flex import Springs
            self.springs = Springs(model, meta, "cpu", 1)

    def flex(self, data):
        """Sets the forces holding the flexing joints, for one physics step."""
        import torch
        s = self.springs
        if data.time == 0:
            mujoco.mj_kinematics(self.model, data)
        T = lambda a: torch.as_tensor(np.asarray(a), dtype=torch.float32)[None]
        s.update(T(data.qpos), T(data.xpos), T(data.xmat[s.forearm.numpy()].reshape(-1, 3, 3)))
        data.qfrc_applied[s.vadr.numpy()] = s.forces(T(data.qpos), T(data.qvel))[0].numpy()

    def joints(self, data) -> np.ndarray:
        """Legs x (yaw, elbow, slide, steer, drive): radians, metres for the slide, and the wheel's turn."""
        return data.qpos[self.qadr]

    def speeds(self, data) -> np.ndarray:
        return data.qvel[self.vadr]

    def drive(self, data, speeds: np.ndarray, effort: np.ndarray | None = None):
        """Sets motor efforts for one physics step. `speeds`: legs x 5, the last the wheel's rim speed (m/s). `effort`:
        feed-forward for yaw, elbow, slide and drive, legs x 5 (steering's is ignored, as in Rapier)."""
        dt = self.model.opt.timestep
        at = self.joints(data)
        if self.targets is None:
            self.targets = at.copy()
        wanted = speeds.copy()
        wanted[:, 4] = wanted[:, 4] / self.radius
        wanted = np.clip(wanted, -self.fastest, self.fastest)
        self.targets = np.clip(self.targets + wanted * dt, at - self.ahead, at + self.ahead)
        known = np.zeros_like(at) if effort is None else effort.copy()
        known[:, 3] = 0
        # The model's actuators subtract onSpeed * speed themselves, and keep the total within strength.
        out = known + self.on_speed * wanted + self.on_position * (self.targets - at)
        data.ctrl[self.act] = out
        if self.springs is not None:
            self.flex(data)
        return np.clip(out - self.on_speed * self.speeds(data), -self.strength, self.strength)

    def pressing(self, data) -> np.ndarray:
        """Force pressing each tyre onto what it stands on, N."""
        out = np.zeros(len(self.tyres))
        f = np.zeros(6)
        for i in range(data.ncon):
            c = data.contact[i]
            for k, g in enumerate(self.tyres):
                if g in (c.geom1, c.geom2):
                    mujoco.mj_contactForce(self.model, data, i, f)
                    if abs(c.frame[2]) >= 0.7:
                        out[k] += abs(f[0])
        return out
