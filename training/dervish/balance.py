"""Learning to balance on two wheels on a bare floor, thousands of robots at once on the GPU (MuJoCo Warp).

The robot starts in the pose the first climb balances in, one wheel lifted, and must stay up for 10 s while it is shoved now
and then. Every robot differs: friction, how hard contacts are, hub mass, motor strength, and how well it senses, from
perfect to half again as bad as sensing.ts's REALISTIC. The motors are driven as physics-sim.ts drives them, from commanded
speeds, 120 times a second. With `flex` (the default), the arms and shin give as the drafted parts would (dervish/flex.py),
each robot's 0.3 to 3 times as stiff, with up to half a degree of play in its bearings and guide.

What the policy sees is what a real robot would sense (sensing.ts): body readings a control step or two late, carried forward
by the measured speeds; a wandering lean error; gyro noise and offset; encoder noise; touch from shin force. The critic also
sees the truth.
"""
import json
import math

import mujoco
import mujoco_warp as mjw
import numpy as np
import torch
import warp as wp
from tensordict import TensorDict

from dervish.flex import Springs
from dervish.robot import MODELS, Robot, load

RATE = 120
JOINTS = ("yaw", "elbow", "slide", "steer", "drive")
# What an action of 1 asks of each motor: rad/s, m/s for the slide, m/s at the rim for the drive.
# What an action of 1 asks, for each leg: yaw and elbow (rad/s, added to what keeps them with the wheels), slide (m/s), steer
# (rad/s) and drive (m/s at the rim); then for the hub: speed ahead and to the left (m/s) and turning (rad/s), in its own axes.
SCALE = torch.tensor([0.1, 0.1, 0.1, 4.0, 0.5])
HUB_SCALE = torch.tensor([0.3, 0.3, 0.5])
# The lifted leg's arms, which have no wheel to follow.
LIFTED_ARMS = 0.3
# REALISTIC in sensing.ts: gyro noise and offset (rad/s), lean error (rad), encoder noise (rad, m for the slide), speed noise (m/s), touch (N).
REAL = dict(gyroNoise=0.003, gyroBias=0.002, tiltError=0.009, encoderNoise=0.0004, slideNoise=0.00001, speedNoise=0.02, touchAt=10.0)
WANDER = 2.0
FALLEN = 0.5
SHOVE_TIME = 0.05
# Penalties: effort squared as a share of strength, each motor at 90% of it or more, and change of action. Lighter, and the
# policy shakes the arms at full strength most of the time, which would cook real motors.
EFFORT, STRAIN, JERK = 0.2, 1.0, 0.05
# And the arms' effort again: standing legs whose arms disagree with where their wheels roll push against each other through
# the floor. Soft arms make that cheap, and a policy trained on them alone leaves its arms fighting at three quarters of their
# strength on stiff ones.
ARM_EFFORT = 1.0
# Each robot's stiffness, as a share of the drafted parts', and play in the arm bearings and the shin's guide, rad.
STIFF = (0.3, 3.0)
PLAY = (0.0, math.radians(0.5))


def wrap(a):
    return torch.remainder(a + math.pi, 2 * math.pi) - math.pi


def rotation(q):
    """Rotation matrices (n, 3, 3) of quaternions (n, 4) w x y z: columns are the body's axes in world terms."""
    w, x, y, z = q.unbind(-1)
    return torch.stack([
        1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y),
        2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x),
        2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y),
    ], -1).reshape(-1, 3, 3)


class Balance:
    """A vectorised environment in rsl-rl's form (rsl_rl.env.VecEnv)."""

    def __init__(self, num_envs=4096, device="cuda", seed=1, episode=10.0, shove=0.15, sensing=(0.0, 1.5), delay=(0, 2), randomise=True,
                 flex=True, stiff=STIFF, play=PLAY):
        self.num_envs, self.device, self.cfg = num_envs, device, {"episode": episode, "shove": shove, "flex": flex}
        self.stiff_range, self.play_range = stiff, play
        self.shove_most, self.sensing_range, self.delay_range, self.randomise = shove, sensing, delay, randomise
        self.gen = torch.Generator(device=device).manual_seed(seed)
        model, meta = load("balance-flex" if flex else "balance")
        self.mjm, self.meta = model, meta
        robot = Robot(model, meta)
        self.lifted = meta["balance"]["lifted"]
        self.dt = 1 / RATE
        self.ticks = int(round(self.dt / model.opt.timestep))
        self.max_episode_length = int(episode * RATE)
        self.num_actions = 18
        n, dev = num_envs, device
        t = lambda a, dtype=torch.float32: torch.as_tensor(np.asarray(a), dtype=dtype, device=dev)
        self.qadr, self.vadr, self.act = (t(x.reshape(-1), torch.long) for x in (robot.qadr, robot.vadr, robot.act))
        self.on_speed, self.on_position, self.strength, self.ahead = (t(np.tile(x, 3)) for x in (robot.on_speed, robot.on_position, robot.strength, robot.ahead))
        self.fastest = t(np.tile(robot.fastest, 3))
        self.radius = meta["wheelRadius"]
        self.scale = SCALE.to(dev).repeat(3, 1)
        self.scale[self.lifted, :2] = LIFTED_ARMS
        self.hub_scale = HUB_SCALE.to(dev)
        self.standing = torch.tensor([k != self.lifted for k in range(3)], device=dev)
        kin = meta["kinematics"]
        self.kin = (kin["hipRadius"], kin["thigh"], kin["forearm"])
        self.mounts = torch.tensor(kin["mounts"], device=dev)
        self.hub = robot.hub
        lut = -np.ones(model.ngeom, dtype=np.int64)
        for k, g in enumerate(robot.tyres):
            lut[g] = k
        self.tyre_of = t(lut, torch.long)

        data = mujoco.MjData(model)
        mujoco.mj_forward(model, data)
        self.pose = t(robot.joints(data).reshape(-1))
        wheels = [data.xpos[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, f"wheel{k}")] for k in range(3)]
        standing = [k for k in range(3) if k != self.lifted]
        a, b = (wheels[k] - [0, 0, self.radius] for k in standing)
        self.pivot, self.line = t(a), t((b - a) / np.linalg.norm(b - a))
        self.start_yaw = meta["balance"]["state"]["body"]["yaw"]

        self.m = mjw.put_model(model, batch_sizes={"geom_friction": n, "geom_solref": n, "body_mass": n, "body_inertia": n, "actuator_forcerange": n})
        self.d = mjw.put_data(model, data, nworld=n, nconmax=16, njmax=96, naconmax=n * 12)
        self.qpos0, self.qvel0 = t(data.qpos), t(data.qvel)
        tt = wp.to_torch
        self.qpos, self.qvel, self.ctrl, self.xfrc = tt(self.d.qpos), tt(self.d.qvel), tt(self.d.ctrl), tt(self.d.xfrc_applied)
        self.friction, self.solref = tt(self.m.geom_friction), tt(self.m.geom_solref)
        self.mass, self.inertia = tt(self.m.body_mass), tt(self.m.body_inertia)
        self.forcerange = tt(self.m.actuator_forcerange)
        self.forcerange0 = self.forcerange[0].clone()
        self.force = tt(self.d.actuator_force)
        self.springs = Springs(model, meta, dev, n) if flex else None
        self.qfrc, self.xpos, self.xmat = tt(self.d.qfrc_applied), tt(self.d.xpos), tt(self.d.xquat)
        self.mass0, self.inertia0, self.friction0, self.solref0 = (x[0].clone() for x in (self.mass, self.inertia, self.friction, self.solref))
        self.contact_ids = wp.array(np.arange(n * 12, dtype=np.int32), dtype=int, device=dev)
        self.forces = wp.zeros(n * 12, dtype=wp.spatial_vector, device=dev)
        self.cgeom, self.cworld, self.cframe = tt(self.d.contact.geom), tt(self.d.contact.worldid), tt(self.d.contact.frame)
        self.nacon, self.cforce = tt(self.d.nacon), tt(self.forces)
        self.reset_mask = torch.zeros(n, dtype=torch.bool, device=dev)
        self.wp_mask = wp.from_torch(self.reset_mask)

        z = lambda *s: torch.zeros(*s, device=dev)
        self.targets = z(n, 15)
        self.actions, self.last_actions = z(n, 18), z(n, 18)
        self.episode_length_buf = torch.zeros(n, dtype=torch.long, device=dev)
        self.pressing = z(n, 3)
        self.scraping = torch.zeros(n, dtype=torch.bool, device=dev)
        self.home = z(n, 2)
        # Each robot's lot: sensing, delay (control steps), motor strength, and its shove.
        self.sense = {k: z(n) for k in REAL}
        self.delay = torch.zeros(n, dtype=torch.long, device=dev)
        self.strong = torch.ones(n, device=dev)
        self.bias, self.lean = z(n, 3), z(n, 2)
        self.past = z(3, n, 11)  # pitch, roll, yaw, tip x, y, velocity x, y, turning, pressing x3; newest first
        self.history = z(n, 2, 7)
        self.next_shove, self.shoving, self.shove_force = z(n), torch.zeros(n, dtype=torch.long, device=dev), z(n, 6)

        self._capture()
        self.reset_where(torch.ones(n, dtype=torch.bool, device=dev))
        self.obs = self._observe(self._truth())

    def _capture(self):
        for _ in range(2):
            mjw.step(self.m, self.d)
            mjw.contact_force(self.m, self.d, self.contact_ids, False, self.forces)
        wp.synchronize()
        with wp.ScopedCapture() as c:
            mjw.step(self.m, self.d)
            mjw.contact_force(self.m, self.d, self.contact_ids, False, self.forces)
        self.graph = c.graph

    # Randomness
    def _u(self, *shape, lo=0.0, hi=1.0):
        return lo + (hi - lo) * torch.rand(*shape, generator=self.gen, device=self.device)

    def _n(self, *shape):
        return torch.randn(*shape, generator=self.gen, device=self.device)

    def reset_where(self, done):
        ids = done.nonzero().squeeze(-1)
        k = len(ids)
        if k == 0:
            return
        self.reset_mask.copy_(done)
        mjw.reset_data(self.m, self.d, reset=self.wp_mask)
        qpos = self.qpos0.repeat(k, 1)
        # Tipped a little about the line between the standing wheels, which stay where they are.
        angle = self._u(k, lo=-0.03, hi=0.03)
        h = angle / 2
        quat = torch.cat([torch.cos(h)[:, None], torch.sin(h)[:, None] * self.line], -1)
        R = rotation(quat)
        qpos[:, 0:3] = self.pivot + torch.einsum("nij,j->ni", R, self.qpos0[0:3] - self.pivot)
        qpos[:, 3:7] = quat
        # Arms a little out of place.
        arms = torch.stack([self.qadr[5 * j + i] for j in range(3) for i in (0, 1)])
        qpos[:, arms] += self._u(k, 6, lo=-0.03, hi=0.03)
        self.qpos[ids] = qpos
        qvel = self.qvel0.repeat(k, 1)
        qvel[:, 0:2] = self._u(k, 2, lo=-0.05, hi=0.05)
        qvel[:, 3:6] = self._u(k, 3, lo=-0.1, hi=0.1)
        self.qvel[ids] = qvel
        self.ctrl[ids] = 0
        self.xfrc[ids] = 0
        self.qfrc[ids] = 0
        self.targets[ids] = qpos[:, self.qadr]
        self.home[ids] = qpos[:, 0:2]
        self.actions[ids] = 0
        self.last_actions[ids] = 0
        self.episode_length_buf[ids] = 0
        self.pressing[ids] = 0
        self.pressing[ids, :] = torch.tensor([60.0, 60.0, 60.0], device=self.device)
        self.pressing[ids, self.lifted] = 0
        # This robot's lot.
        if self.randomise:
            self.friction[ids] = self.friction0
            self.friction[ids, :, 0] = self._u(k, 1, lo=0.6, hi=1.0)
            self.solref[ids] = self.solref0
            self.solref[ids, :, 0] = self._u(k, 1, lo=0.003, hi=0.01)
            m = self._u(k, lo=0.85, hi=1.15)
            self.mass[ids] = self.mass0
            self.mass[ids, self.hub] = self.mass0[self.hub] * m
            self.inertia[ids] = self.inertia0
            self.inertia[ids, self.hub] = self.inertia0[self.hub] * m[:, None]
            self.strong[ids] = self._u(k, lo=0.8, hi=1.0)
            self.forcerange[ids] = self.forcerange0 * self.strong[ids, None, None]
        lo, hi = self.sensing_range
        level = self._u(k, lo=lo, hi=hi)
        for name, v in REAL.items():
            self.sense[name][ids] = v * level
        if self.springs is not None:
            sp = self.springs
            sp.stiff[ids] = self._u(k, lo=self.stiff_range[0], hi=self.stiff_range[1])
            sp.joint_play[ids] = self._u(k, lo=self.play_range[0], hi=self.play_range[1])
            sp.guide_play[ids] = self._u(k, lo=self.play_range[0], hi=self.play_range[1])
            # Where every arm now is, for the springs' stiffness.
            mjw.kinematics(self.m, self.d)
            self._update_springs()
        self.delay[ids] = torch.randint(self.delay_range[0], self.delay_range[1] + 1, (k,), generator=self.gen, device=self.device)
        self.bias[ids] = self._n(k, 3) * self.sense["gyroBias"][ids, None]
        self.lean[ids] = self._n(k, 2)
        self.next_shove[ids] = self._u(k, lo=0.5, hi=3.0)
        self.shoving[ids] = 0
        self.history[ids] = 0
        truth = self._truth()
        for i in range(3):
            self.past[i, ids] = truth["reading"][ids]

    def _truth(self):
        q = self.qpos[:, 3:7]
        R = rotation(q)
        x, y, zaxis = R[:, :, 0], R[:, :, 1], R[:, :, 2]
        c, s = math.cos(self.start_yaw), math.sin(self.start_yaw)
        ahead, left = x * c + y * s, -x * s + y * c
        pitch = torch.asin(torch.clamp(-ahead[:, 2], -1, 1))
        roll = torch.atan2(left[:, 2], zaxis[:, 2])
        yaw = torch.atan2(ahead[:, 1], ahead[:, 0])
        spin = torch.einsum("nij,nj->ni", R, self.qvel[:, 3:6])
        v = self.qvel[:, 0:2]
        reading = torch.cat([pitch[:, None], roll[:, None], yaw[:, None], spin[:, 0:2], v, spin[:, 2:3], self.pressing], -1)
        return {"reading": reading, "joints": self.qpos[:, self.qadr], "p": self.qpos[:, 0:3]}

    def _heading(self, yaw, v):
        c, s = torch.cos(yaw), torch.sin(yaw)
        return torch.stack([c * v[:, 0] + s * v[:, 1], -s * v[:, 0] + c * v[:, 1]], -1)

    def _observe(self, truth):
        n = self.num_envs
        r = truth["reading"]
        self.past = torch.roll(self.past, 1, 0)
        self.past[0] = r
        late = self.past[self.delay, torch.arange(n, device=self.device)]
        sn = self.sense
        ahead = self.delay * self.dt
        pitch, roll, yaw = late[:, 0], late[:, 1], late[:, 2]
        wx, wy = late[:, 3], late[:, 4]
        c, s = torch.cos(yaw), torch.sin(yaw)
        pitch = pitch + sn["tiltError"] * self.lean[:, 0] + (c * wy - s * wx) * ahead
        roll = roll + sn["tiltError"] * self.lean[:, 1] + (c * wx + s * wy) * ahead
        g = sn["gyroNoise"][:, None]
        tip = late[:, 3:5] + self.bias[:, 0:2] + g * self._n(n, 2)
        vel = late[:, 5:7] + sn["speedNoise"][:, None] * self._n(n, 2)
        turning = late[:, 7] + self.bias[:, 2] + sn["gyroNoise"] * self._n(n)
        touching = (late[:, 8:11] >= sn["touchAt"][:, None]) & (late[:, 8:11] > 1)
        joints = truth["joints"] + self._n(n, 15) * torch.where(
            torch.arange(15, device=self.device) % 5 == 2, sn["slideNoise"][:, None], sn["encoderNoise"][:, None])
        off = (joints - self.pose).reshape(n, 3, 5)
        off[:, :, 3] = wrap(off[:, :, 3])
        off = off[:, :, :4].reshape(n, 12)
        body = torch.cat([pitch[:, None], roll[:, None], self._heading(yaw, tip), self._heading(yaw, vel), turning[:, None]], -1)
        actor = torch.cat([body, self.history.reshape(n, 14), off, touching.float(), self.actions], -1)
        self.history = torch.cat([body[:, None], self.history[:, :1]], 1)
        # The critic also sees the truth, and this robot's lot.
        ty = r[:, 2]
        true = torch.cat([r[:, 0:2], self._heading(ty, r[:, 3:5]), self._heading(ty, r[:, 5:7]), r[:, 7:8], r[:, 8:11] / 100,
                          truth["p"][:, 0:2] - self.home, self.friction[:, 0:1, 0], self.solref[:, 0:1, 0] * 100,
                          self.mass[:, self.hub:self.hub + 1] / 6, self.delay[:, None].float(), self.strong[:, None]] + self._lot_flex(), -1)
        return TensorDict({"policy": actor, "critic": torch.cat([actor, true], -1)}, batch_size=[n])

    def _update_springs(self):
        sp = self.springs
        R = rotation(self.xmat[:, sp.forearm].reshape(-1, 4)).reshape(self.num_envs, -1, 3, 3)
        sp.update(self.qpos, self.xpos, R)

    def _lot_flex(self):
        if self.springs is None:
            return []
        sp = self.springs
        return [sp.stiff[:, None], torch.rad2deg(sp.joint_play)[:, None] * 10, torch.rad2deg(sp.guide_play)[:, None] * 10]

    def get_observations(self):
        return self.obs

    def _drive(self, commands):
        at = self.qpos[:, self.qadr]
        self.targets = torch.clamp(self.targets + commands * self.mjm.opt.timestep, at - self.ahead, at + self.ahead)
        # The actuators subtract onSpeed * speed themselves, implicitly, and keep within strength (see robot.py).
        self.ctrl[:, self.act] = self.on_speed * commands + self.on_position * (self.targets - at)

    def _press(self):
        n = self.num_envs
        count = self.cgeom.shape[0]
        valid = torch.arange(count, device=self.device) < self.nacon[0]
        g = self.cgeom.long().clamp(min=0)
        k = torch.maximum(self.tyre_of[g[:, 0]], self.tyre_of[g[:, 1]])
        upright = self.cframe[:, 0, 2].abs() >= 0.7
        use = valid & upright & (k >= 0)
        w = self.cworld.long().clamp(0, n - 1)
        out = torch.zeros(n * 3, device=self.device)
        out.index_add_(0, w * 3 + k.clamp(min=0), torch.where(use, self.cforce[:, 0].abs(), 0.0))
        # Anything but a tyre on the floor: robot parts don't touch each other, so any other contact is one.
        scrape = torch.zeros(n, device=self.device)
        scrape.index_add_(0, w, (valid & (k < 0)).float())
        self.scraping |= scrape > 0
        return out.reshape(n, 3)

    def commands(self, actions, joints):
        """Motor speeds from actions. The arms of a standing leg move as they must for its wheel to roll as asked while the hub
        moves as asked (so that wheels and arms don't fight), plus whatever the policy adds; see learned.ts's follow()."""
        n = actions.shape[0]
        a = actions[:, :15].reshape(n, 3, 5) * self.scale
        hub = actions[:, 15:18] * self.hub_scale
        q = joints.reshape(n, 3, 5)
        hip, thigh, forearm = self.kin
        A = self.mounts + q[:, :, 0]
        O = A + q[:, :, 1]
        roll = O + q[:, :, 3]
        px = hip * torch.cos(self.mounts) + thigh * torch.cos(A) + forearm * torch.cos(O)
        py = hip * torch.sin(self.mounts) + thigh * torch.sin(A) + forearm * torch.sin(O)
        drive = a[:, :, 4]
        vx = drive * torch.cos(roll) - hub[:, None, 0] + hub[:, None, 2] * py
        vy = drive * torch.sin(roll) - hub[:, None, 1] - hub[:, None, 2] * px
        j11, j12 = -thigh * torch.sin(A) - forearm * torch.sin(O), -forearm * torch.sin(O)
        j21, j22 = thigh * torch.cos(A) + forearm * torch.cos(O), forearm * torch.cos(O)
        det = j11 * j22 - j12 * j21
        det = torch.where(det.abs() < 1e-3, torch.full_like(det, 1e-3), det)
        follow_yaw, follow_elbow = (j22 * vx - j12 * vy) / det, (-j21 * vx + j11 * vy) / det
        out = a.clone()
        out[:, :, 0] = a[:, :, 0] + torch.where(self.standing, follow_yaw, 0.0)
        out[:, :, 1] = a[:, :, 1] + torch.where(self.standing, follow_elbow, 0.0)
        out[:, :, 4] = drive / self.radius
        return torch.clamp(out.reshape(n, 15), -self.fastest, self.fastest)

    def step(self, actions):
        n = self.num_envs
        self.last_actions = self.actions
        self.actions = torch.clamp(actions, -3, 3)
        commands = self.commands(self.actions, self.qpos[:, self.qadr])
        # Shoves, as research/shoves.ts gives them: a change of speed over 0.05 s, and a turn.
        t = self.episode_length_buf.float() * self.dt
        start = (t >= self.next_shove) & (self.shoving == 0) & (self.next_shove > 0)
        if self.shove_most > 0 and start.any():
            ids = start.nonzero().squeeze(-1)
            k = len(ids)
            size = self._u(k, hi=self.shove_most)
            angle = self._u(k, hi=2 * math.pi)
            turn = self._u(k, lo=-0.5, hi=0.5)
            total = self.meta["totalMass"]
            f = torch.zeros(k, 6, device=self.device)
            f[:, 0] = size * torch.cos(angle) * total / SHOVE_TIME
            f[:, 1] = size * torch.sin(angle) * total / SHOVE_TIME
            f[:, 5] = turn * self.meta["mass"]["hub"] * self.meta["hubRadius"] ** 2 / 2 / SHOVE_TIME
            self.shove_force[ids] = f
            self.shoving[ids] = int(round(SHOVE_TIME / self.dt))
            self.next_shove[ids] = t[ids] + self._u(k, lo=1.5, hi=4.0)
        pushing = self.shoving > 0
        self.xfrc[:, self.hub] = torch.where(pushing[:, None], self.shove_force, 0.0)
        self.shoving = torch.clamp(self.shoving - 1, min=0)
        pressed = torch.zeros(n, 3, device=self.device)
        self.scraping = torch.zeros(n, dtype=torch.bool, device=self.device)
        if self.springs is not None:
            self._update_springs()
        for _ in range(self.ticks):
            self._drive(commands)
            if self.springs is not None:
                self.qfrc[:, self.springs.vadr.reshape(-1)] = self.springs.forces(self.qpos, self.qvel).reshape(n, -1)
            wp.capture_launch(self.graph)
            pressed += self._press()
        self.pressing = pressed / self.ticks
        self.episode_length_buf += 1
        # The lean error wanders.
        keep = math.exp(-self.dt / WANDER)
        self.lean = keep * self.lean + math.sqrt(1 - keep * keep) * self._n(n, 2)

        truth = self._truth()
        r = truth["reading"]
        broken = ~torch.isfinite(self.qpos).all(-1) | ~torch.isfinite(self.qvel).all(-1)
        r = torch.nan_to_num(r)
        tilt = torch.maximum(r[:, 0].abs(), r[:, 1].abs())
        landed = self.pressing[:, self.lifted] > 1
        fallen = (tilt > FALLEN) | landed | self.scraping | broken | (truth["p"][:, 2] < 0.5)
        timeout = self.episode_length_buf >= self.max_episode_length
        reward = self._reward(r, truth, fallen)
        done = fallen | timeout
        extras = {"time_outs": timeout & ~fallen, "log": self._log(r, truth, fallen, done)}
        # Observe before reset, then observe again for those reset: rsl-rl bootstraps time-outs from the value of the new one,
        # which is close enough over 10 s.
        if done.any():
            self.reset_where(done)
            truth = self._truth()
        self.obs = self._observe(truth)
        return self.obs, reward, done, extras

    def _reward(self, r, truth, fallen):
        n = self.num_envs
        tilt2 = r[:, 0] ** 2 + r[:, 1] ** 2
        tip2 = r[:, 3] ** 2 + r[:, 4] ** 2
        v2 = r[:, 5] ** 2 + r[:, 6] ** 2
        away = ((truth["p"][:, 0:2] - self.home) ** 2).sum(-1)
        off = (truth["joints"] - self.pose).reshape(n, 3, 5)
        off[:, :, 3] = wrap(off[:, :, 3])
        # The lifted leg is held closer: swung about as a counterweight, it balances the robot, but at full strength all the
        # time, and on the stairs it has somewhere to go.
        joint_scale = torch.tensor([[0.2, 0.2, 0.02, 1.0]] * 3, device=self.device)
        joint_scale[self.lifted] = torch.tensor([0.04, 0.04, 0.01, 1.0], device=self.device)
        pose = ((off[:, :, :4] / joint_scale) ** 2).sum((-1, -2))
        share = (self.force[:, self.act] / (self.strength * self.strong[:, None])).abs()
        effort = (share ** 2).sum(-1)
        straining = (share >= 0.9).float().sum(-1)
        arms = share.reshape(n, 3, 5)[:, :, :2]
        arm_effort = (arms ** 2).sum((-1, -2))
        jerk = ((self.actions - self.last_actions) ** 2).sum(-1)
        terms = {
            "alive": torch.ones(n, device=self.device),
            "upright": torch.exp(-tilt2 / 0.03 ** 2),
            "home": 0.5 * torch.exp(-away / 0.15 ** 2),
            "tipping": -0.05 * tip2,
            "moving": -0.3 * v2 - 0.05 * r[:, 7] ** 2,
            "pose": -0.02 * pose,
            "effort": -EFFORT * effort,
            "arm_effort": -ARM_EFFORT * arm_effort,
            "straining": -STRAIN * straining,
            "jerk": -JERK * jerk,
            "fallen": -50.0 * fallen.float(),
        }
        self.terms = terms
        return sum(terms.values()) * (1 / 3)

    def _log(self, r, truth, fallen, done):
        out = {f"/reward/{k}": v.mean() for k, v in self.terms.items()}
        out["/episode/fallen"] = fallen.float().mean()
        out["/state/tilt_deg"] = torch.rad2deg(torch.maximum(r[:, 0].abs(), r[:, 1].abs())).mean()
        out["/state/away_m"] = (truth["p"][:, 0:2] - self.home).norm(dim=-1).mean()
        return out
