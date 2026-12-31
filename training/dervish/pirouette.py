"""Learning the pirouette on the floor: following the plan for "Pirouette on the floor" (src/core/reference.ts, written to
training/models/pirouette.json by tools/mjcf.ts) while every leg in turn lifts, swings round and comes down again, thousands
of robots at once on the GPU.

The plan says where the hub and every joint should be at each moment, and the motor speeds and efforts that would keep them
there if nothing went wrong. The policy adds corrections, as the rule-based driver does with its own: to the hub's motion
(the arms of standing legs follow, as in Balance), to each wheel's rolling, steering and shin, and a little to each arm.
It sees what a real robot would (as Balance), how far each joint is from where the plan has it, where the plan has the hub
going, how far the hub seems to be from its place, and which wheels the plan has down now and over the next half second.

Each robot starts at some moment of the plan, in the plan's state then, and runs to its end. Rewarded for staying up and level,
near where the plan has the hub and in the plan's pose; penalised for the hub's acceleration other than the plan's (a smooth
hub path), for loads that change suddenly, for effort, for jerky actions, and for falling. Every robot differs as in Balance,
including stiffness and play.
"""
import json
import math

import mujoco
import mujoco_warp as mjw
import numpy as np
import torch
import warp as wp
from tensordict import TensorDict

from dervish.balance import (ARM_EFFORT, EFFORT, FALLEN, HUB_SCALE, JERK, LIFTED_ARMS, PLAY, REAL, SCALE, SHOVE_TIME, STIFF,
                             STRAIN, WANDER, Balance, rotation, wrap)
from dervish.flex import Springs
from dervish.robot import MODELS, Robot, load

RATE = 120
COURSE = "pirouette-on-the-floor"
# Plan frames ahead that the policy is told which wheels are down at: now, a quarter and half a second on.
AHEAD = (0, 30, 60)
# How far from its place the hub may get, m, and its heading, rad, before the run counts as lost.
LOST, ASTRAY = 0.25, 0.5
# Falls are counted by stretches of this many frames, and fade by this much each step (see `focus`).
BIN, FADE = 60, 0.9995
# A wheel the plan has this far up, m, that presses on the floor has come down where it shouldn't.
UP = 0.03


def quat_z(angle):
    h = angle / 2
    z = torch.zeros_like(h)
    return torch.stack([torch.cos(h), z, z, torch.sin(h)], -1)


class Pirouette(Balance):
    """A vectorised environment in rsl-rl's form. Shares Balance's sensing, shoves, contacts, motors and springs."""
    # What an action of 1 asks of each leg, and of the arms of one in the air.
    scales, lifted_arms = SCALE, LIFTED_ARMS
    # How firmly wheels hold against sliding (MuJoCo's impratio, with elliptic cones); None leaves the model's own setting.
    grip = None

    def __init__(self, num_envs=4096, device="cuda", seed=1, shove=0.15, sensing=(0.0, 1.5), delay=(0, 2), randomise=True,
                 flex=True, stiff=STIFF, play=PLAY, from_start=0.3, course=COURSE, reference="pirouette.json", lanes=None, weights=None, see_ground=True, focus=0.0, aloft=0.0):
        self.num_envs, self.device = num_envs, device
        self.shove_most, self.sensing_range, self.delay_range, self.randomise = shove, sensing, delay, randomise
        self.stiff_range, self.play_range, self.from_start = stiff, play, from_start
        self.gen = torch.Generator(device=device).manual_seed(seed)
        model, meta = load(f"{course}-flex" if flex else course)
        if self.grip:
            model.opt.cone, model.opt.impratio = mujoco.mjtCone.mjCONE_ELLIPTIC, self.grip
        self.mjm, self.meta = model, meta
        robot = Robot(model, meta)
        ref = json.loads((MODELS / reference).read_text())
        # One reference, or several side by side (the yard, src/core/yard.ts): frames of all of them in one list, each robot in one.
        every = ref["lanes"] if "lanes" in ref else [ref]
        chosen = list(range(len(every))) if lanes is None else list(lanes)
        self.lane_names = [every[i].get("name", course) for i in chosen]
        # How often each lane is chosen when a robot starts again: harder ones more often, if asked.
        self.lane_weights = torch.tensor([1.0] * len(chosen) if weights is None else [float(w) for w in weights], device=device)
        n, dev = num_envs, device
        t = lambda a, dtype=torch.float32: torch.as_tensor(np.asarray(a), dtype=dtype, device=dev)
        f = [x for i in chosen for x in every[i]["frames"]]
        self.frames = len(f)
        sizes = [len(every[i]["frames"]) for i in chosen]
        self.length = t(sizes, torch.long)
        self.offset = t(np.cumsum([0] + sizes[:-1]), torch.long)
        self.first_of = torch.repeat_interleave(self.offset, self.length)
        self.end_of = self.first_of + torch.repeat_interleave(self.length, self.length) - 1
        # `focus`: of the runs that start partway, the share that start shortly before somewhere robots fall often. Falls and time
        # spent are counted for each stretch of BIN frames, older ones fading.
        self.focus = focus
        # `aloft`: the share that start with a wheel up, or up to 0.3 s before: balancing is the hard part, and little of the time.
        self.aloft = aloft
        self.lane_of = torch.repeat_interleave(torch.arange(len(sizes), device=dev), self.length)
        self.falls = torch.zeros(len(f) // BIN + 1, device=dev)
        self.spent = torch.zeros_like(self.falls)
        self.ref_p = t([x["p"] for x in f])
        self.ref_yaw = t([x["yaw"] for x in f])
        self.ref_joints = t([x["joints"] for x in f])          # T, 3, 4
        self.ref_speeds = t([x["speeds"] for x in f])          # T, 3, 5
        self.ref_effort = t([x["effort"] for x in f])          # T, 3, 4
        self.ref_planted = t([x["planted"] for x in f], torch.bool)
        self.ref_lift = t([x["lift"] for x in f])
        # The ground's height around each wheel (src/core/yard.ts's SPOTS), from the map mjcf.ts made, if the yard has one.
        hm = ref.get("heights") if see_ground else None
        self.ground = None
        if hm:
            nx, ny = hm["size"]
            raw = np.fromfile(MODELS / hm["file"], dtype=np.uint16).reshape(hm["places"], nx, ny)
            self.ground = torch.as_tensor(raw.astype(np.float32) / 1000, device=dev)
            self.ground_from, self.ground_step, self.ground_seen = hm["from"], hm["step"], hm["seen"]
            self.spots = t(hm["spots"])                         # 9, 2: ahead, left of each wheel, m
            self.lane_place = t([every[i]["place"] for i in chosen], torch.long)
            # Where each lane's place is: laid out in a square (tools/basics.ts), or in a row (tools/mjcf.ts).
            self.lane_at = t([every[i].get("at") or [0.0, every[i]["place"] * ref["laneWidth"]] for i in chosen])
            self.wheel_ids = t([mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, f"wheel{leg}") for leg in range(3)], torch.long)
        self._more(ref, [every[i] for i in chosen], f)
        if aloft > 0:
            self._find_aloft()
        self.cfg = {"course": course, "reference": reference, "lanes": self.lane_names, "flex": flex, "frames": self.frames, "sees_ground": hm is not None}
        self.dt = 1 / RATE
        self.ticks = int(round(self.dt / model.opt.timestep))
        self.max_episode_length = max(sizes) - 1
        self.num_actions = 18
        self.qadr, self.vadr, self.act = (t(x.reshape(-1), torch.long) for x in (robot.qadr, robot.vadr, robot.act))
        self.on_speed, self.on_position, self.strength, self.ahead = (t(np.tile(x, 3)) for x in (robot.on_speed, robot.on_position, robot.strength, robot.ahead))
        self.fastest = t(np.tile(robot.fastest, 3))
        self.radius = meta["wheelRadius"]
        kin = meta["kinematics"]
        self.kin = (kin["hipRadius"], kin["thigh"], kin["forearm"])
        self.mounts = torch.tensor(kin["mounts"], device=dev)
        self.hub = robot.hub
        self.hub_scale = HUB_SCALE.to(dev)
        lut = -np.ones(model.ngeom, dtype=np.int64)
        for k, g in enumerate(robot.tyres):
            lut[g] = k
        # The floor and the 1 mm mat count as ground; anything else touched (walls, stairs) is scraping.
        self.tyre_of = t(lut, torch.long)
        self.start_yaw = meta["starts"][course]["body"]["yaw"]

        data = mujoco.MjData(model)
        mujoco.mj_forward(model, data)
        self.m = mjw.put_model(model, batch_sizes={"geom_friction": n, "geom_solref": n, "body_mass": n, "body_inertia": n, "actuator_forcerange": n})
        self.d = mjw.put_data(model, data, nworld=n, nconmax=24, njmax=128, naconmax=n * 16)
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
        self.contact_ids = wp.array(np.arange(n * 16, dtype=np.int32), dtype=int, device=dev)
        self.forces = wp.zeros(n * 16, dtype=wp.spatial_vector, device=dev)
        self.cgeom, self.cworld, self.cframe = tt(self.d.contact.geom), tt(self.d.contact.worldid), tt(self.d.contact.frame)
        self.nacon, self.cforce = tt(self.d.nacon), tt(self.forces)
        self.reset_mask = torch.zeros(n, dtype=torch.bool, device=dev)
        self.wp_mask = wp.from_torch(self.reset_mask)
        self.drive_q = self.qadr.reshape(3, 5)[:, 4]

        z = lambda *s: torch.zeros(*s, device=dev)
        self.targets = z(n, 15)
        self.actions, self.last_actions = z(n, 18), z(n, 18)
        self.episode_length_buf = torch.zeros(n, dtype=torch.long, device=dev)
        self.start = torch.zeros(n, dtype=torch.long, device=dev)
        self.lane = torch.zeros(n, dtype=torch.long, device=dev)
        self.pressing, self.last_pressing = z(n, 3), z(n, 3)
        self.scraping = torch.zeros(n, dtype=torch.bool, device=dev)
        self.last_v = z(n, 2)
        self.odometry = z(n, 2)
        self.facing_error = z(n)
        self.ground_error = z(n)
        self.sense = {k: z(n) for k in REAL}
        self.delay = torch.zeros(n, dtype=torch.long, device=dev)
        self.strong = torch.ones(n, device=dev)
        self.bias, self.lean = z(n, 3), z(n, 2)
        self.past = z(3, n, 11)
        self.history = z(n, 2, 7)
        self.next_shove, self.shoving, self.shove_force = z(n), torch.zeros(n, dtype=torch.long, device=dev), z(n, 6)

        self._capture()
        self.reset_where(torch.ones(n, dtype=torch.bool, device=dev))
        self.obs = self._observe(self._truth())

    def _more(self, ref, lanes, frames):
        """For kinds of follower that need more from the reference."""

    def _find_aloft(self):
        up = (~self.ref_planted).any(-1)
        soon = up.clone()
        for a in range(4, 37, 4):
            soon |= up[self._later(torch.arange(self.frames, device=self.device), a)]
        # As likely as their exercises are, however long each has a wheel up.
        weight = soon.float()
        each = torch.zeros(len(self.length), device=self.device).index_add_(0, self.lane_of, weight)
        self.aloft_weight = weight / each[self.lane_of].clamp(min=1) * self.lane_weights[self.lane_of]

    # The plan
    @property
    def frame(self):
        return self.offset[self.lane] + torch.minimum(self.start + self.episode_length_buf, self.length[self.lane] - 1)

    def _later(self, k, by=1):
        """The frame `by` after k, or the last of its reference."""
        return torch.minimum(k + by, self.end_of[k])

    def _plan_qpos(self, k):
        """MuJoCo's state for frame(s) k, as the plan has it: hub, joints, and velocities."""
        m = len(k)
        qpos = self.qpos0.repeat(m, 1)
        qpos[:, 0:3] = self.ref_p[k]
        qpos[:, 3:7] = quat_z(self.ref_yaw[k] - self.start_yaw)
        j = self.ref_joints[k]                                   # m, 3, 4
        idx = self.qadr.reshape(3, 5)
        for leg in range(3):
            qpos[:, idx[leg, :4]] = j[:, leg]
        qvel = self.qvel0.repeat(m, 1) * 0
        k1 = self._later(k)
        qvel[:, 0:3] = (self.ref_p[k1] - self.ref_p[k]) * RATE
        qvel[:, 5] = (self.ref_yaw[k1] - self.ref_yaw[k]) * RATE
        v = self.vadr.reshape(3, 5)
        s = self.ref_speeds[k]
        for leg in range(3):
            qvel[:, v[leg, :4]] = s[:, leg, :4]
            qvel[:, v[leg, 4]] = s[:, leg, 4] / self.radius
        return qpos, qvel

    def reset_where(self, done):
        ids = done.nonzero().squeeze(-1)
        k = len(ids)
        if k == 0:
            return
        self.reset_mask.copy_(done)
        mjw.reset_data(self.m, self.d, reset=self.wp_mask)
        # Somewhere along the plan, or at its start; never in its last half second.
        lane = torch.multinomial(self.lane_weights, k, replacement=True, generator=self.gen)
        at = (self._u(k) * (self.length[lane] - RATE // 2).clamp(min=1)).long()
        if self.focus > 0:
            # How likely a robot is to fall in each stretch; capped, so that a hopeless one doesn't take every start.
            risk = (self.falls / (self.spent / BIN + 1)).clamp(max=0.3) + 1e-4
            where = torch.multinomial(risk, k, replacement=True, generator=self.gen) * BIN + (self._u(k) * BIN).long()
            where = where.clamp(max=self.frames - 1)
            near = self.lane_of[where]
            early = (where - self.offset[near] - ((0.25 + 1.75 * self._u(k)) * RATE).long()).clamp(min=0)
            early = torch.minimum(early, self.length[near] - RATE // 2)
            pick = self._u(k) < self.focus
            lane, at = torch.where(pick, near, lane), torch.where(pick, early, at)
        if self.aloft > 0:
            where = torch.multinomial(self.aloft_weight, k, replacement=True, generator=self.gen)
            pick = self._u(k) < self.aloft
            near = self.lane_of[where]
            lane = torch.where(pick, near, lane)
            at = torch.where(pick, torch.minimum(where - self.offset[near], self.length[near] - RATE // 2), at)
        at = torch.where(self._u(k) < self.from_start, torch.zeros_like(at), at)
        self.lane[ids] = lane
        self.start[ids] = at
        self.episode_length_buf[ids] = 0
        g = self.offset[lane] + at
        qpos, qvel = self._plan_qpos(g)
        # A little off: tipped, arms out of place, moving a little.
        tip = self._u(k, 2, lo=-0.02, hi=0.02)
        h = torch.stack([torch.ones(k, device=self.device), tip[:, 0] / 2, tip[:, 1] / 2, torch.zeros(k, device=self.device)], -1)
        q = qpos[:, 3:7]
        w1, x1, y1, z1 = h.unbind(-1)
        w2, x2, y2, z2 = q.unbind(-1)
        qpos[:, 3:7] = torch.nn.functional.normalize(torch.stack([
            w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2, w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
            w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2, w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2], -1), dim=-1)
        arms = torch.stack([self.qadr[5 * j + i] for j in range(3) for i in (0, 1)])
        qpos[:, arms] += self._u(k, 6, lo=-0.02, hi=0.02)
        qvel[:, 0:2] += self._u(k, 2, lo=-0.03, hi=0.03)
        self.qpos[ids] = qpos
        self.qvel[ids] = qvel
        self.ctrl[ids] = 0
        self.xfrc[ids] = 0
        self.qfrc[ids] = 0
        self.targets[ids] = qpos[:, self.qadr]
        self.actions[ids] = 0
        self.last_actions[ids] = 0
        weight = self.meta["totalMass"] * 9.81
        self.pressing[ids] = torch.where(self.ref_planted[g], weight / 3, 0.0)
        self.last_pressing[ids] = self.pressing[ids]
        self.last_v[ids] = qvel[:, 0:2]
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
        self.delay[ids] = torch.randint(self.delay_range[0], self.delay_range[1] + 1, (k,), generator=self.gen, device=self.device)
        self.bias[ids] = self._n(k, 3) * self.sense["gyroBias"][ids, None]
        self.lean[ids] = self._n(k, 2)
        # Where it thinks it is drifts from where it is, as wheel odometry would: up to about 20 mm at realistic sensing.
        self.odometry[ids] = self._n(k, 2) * 0.01 * level[:, None]
        # And which way it thinks it faces, as the gyro's drift and the cameras' fixes leave it: about 0.02 rad.
        self.facing_error[ids] = self._n(k) * 0.02 * level
        # And how high it thinks the ground is, as cameras would see it: off by about 5 mm, and noisy.
        self.ground_error[ids] = self._n(k) * 0.005 * level
        self.ground_noise = self.sense["encoderNoise"] / REAL["encoderNoise"] * 0.003
        if self.springs is not None:
            sp = self.springs
            sp.stiff[ids] = self._u(k, lo=self.stiff_range[0], hi=self.stiff_range[1])
            sp.joint_play[ids] = self._u(k, lo=self.play_range[0], hi=self.play_range[1])
            sp.guide_play[ids] = self._u(k, lo=self.play_range[0], hi=self.play_range[1])
            mjw.kinematics(self.m, self.d)
            self._update_springs()
        self.next_shove[ids] = self._u(k, lo=0.5, hi=3.0)
        self.shoving[ids] = 0
        self.history[ids] = 0
        truth = self._truth()
        for i in range(3):
            self.past[i, ids] = truth["reading"][ids]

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
        k = self.frame
        off = joints.reshape(n, 3, 5)[:, :, :4] - self.ref_joints[k]
        off[:, :, 3] = wrap(off[:, :, 3])
        body = torch.cat([pitch[:, None], roll[:, None], self._heading(yaw, tip), self._heading(yaw, vel), turning[:, None]], -1)
        # The plan: which wheels are down now and soon, how it has the hub moving, how far the hub seems to be from its place,
        # and how far it seems to be turned from the plan's heading.
        soon = torch.cat([self.ref_planted[self._later(k, a)].float() for a in AHEAD], -1)
        k1 = self._later(k)
        going = self._heading(yaw, (self.ref_p[k1, :2] - self.ref_p[k, :2]) * RATE)
        turn = (self.ref_yaw[k1] - self.ref_yaw[k]) * RATE
        place = self._heading(yaw, self.ref_p[k, :2] - (truth["p"][:, :2] + self.odometry))
        facing = wrap(self.ref_yaw[k] - self._yaw(truth) - self.facing_error)
        plan = torch.cat([soon, going, turn[:, None], place, facing[:, None]], -1)
        actor = torch.cat([body, self.history.reshape(n, 14), off.reshape(n, 12), touching.float(), self.actions, plan]
                          + ([self._seen_ground(r[:, 2])] if self.ground is not None else []), -1)
        self.history = torch.cat([body[:, None], self.history[:, :1]], 1)
        ty = r[:, 2]
        true = torch.cat([r[:, 0:2], self._heading(ty, r[:, 3:5]), self._heading(ty, r[:, 5:7]), r[:, 7:8], r[:, 8:11] / 100,
                          self._heading(ty, self.ref_p[k, :2] - truth["p"][:, :2]), wrap(self.ref_yaw[k] - self._yaw(truth))[:, None],
                          ((k - self.offset[self.lane]).float() / self.length[self.lane])[:, None],
                          self.friction[:, 0:1, 0], self.solref[:, 0:1, 0] * 100, self.mass[:, self.hub:self.hub + 1] / 6,
                          self.delay[:, None].float(), self.strong[:, None]] + self._lot_flex(), -1)
        return TensorDict({"policy": actor, "critic": torch.cat([actor, true], -1)}, batch_size=[n])

    def _seen_ground(self, yaw):
        """The ground's height at SPOTS around each wheel, turned with the body, above the wheel's bottom: n, 27."""
        n = self.num_envs
        w = self.xpos[:, self.wheel_ids]                     # n, 3, 3: wheel centres
        c, s = torch.cos(yaw)[:, None, None], torch.sin(yaw)[:, None, None]
        sx, sy = self.spots[:, 0], self.spots[:, 1]
        place = self.lane_place[self.lane]
        at = self.lane_at[self.lane]
        x = w[:, :, 0:1] - at[:, 0, None, None] + c * sx - s * sy
        y = w[:, :, 1:2] - at[:, 1, None, None] + s * sx + c * sy
        g = self.ground
        fi = ((x - self.ground_from[0]) / self.ground_step).clamp(0, g.shape[1] - 1.001)
        fj = ((y - self.ground_from[1]) / self.ground_step).clamp(0, g.shape[2] - 1.001)
        i0, j0 = fi.floor().long(), fj.floor().long()
        u, v = fi - i0, fj - j0
        p = place[:, None, None].expand_as(i0)
        h = (g[p, i0, j0] * (1 - u) * (1 - v) + g[p, i0 + 1, j0] * u * (1 - v) + g[p, i0, j0 + 1] * (1 - u) * v + g[p, i0 + 1, j0 + 1] * u * v)
        bottom = w[:, :, 2:3] - self.radius
        seen = h - bottom + self.ground_error[:, None, None] + self.ground_noise[:, None, None] * self._n(n, 3, 9)
        return seen.clamp(-self.ground_seen, self.ground_seen).reshape(n, 27)

    def _yaw(self, truth):
        """The hub's heading as the plan counts it (BodyPose.yaw, not wrapped): the start's plus how far it has turned."""
        q = self.qpos[:, 3:7]
        R = rotation(q)
        return self.start_yaw + torch.atan2(R[:, 1, 0], R[:, 0, 0])

    def commands(self, actions, joints, planted=None):
        """The plan's speeds, and the policy's corrections: to the hub, which a standing leg's arms follow, and to each leg."""
        n = actions.shape[0]
        k = self.frame
        planted = self.ref_planted[k] if planted is None else planted
        scale = self.scales.to(self.device).expand(n, 3, 5).clone()
        scale[:, :, :2] = torch.where(planted[:, :, None], scale[:, :, :2], torch.full_like(scale[:, :, :2], self.lifted_arms))
        a = actions[:, :15].reshape(n, 3, 5) * scale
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
        out = a.clone()
        out[:, :, 0] = a[:, :, 0] + torch.where(planted, (j22 * vx - j12 * vy) / det, 0.0)
        out[:, :, 1] = a[:, :, 1] + torch.where(planted, (-j21 * vx + j11 * vy) / det, 0.0)
        ff = self.ref_speeds[k]
        out[:, :, :4] += ff[:, :, :4]
        out[:, :, 4] = (drive + ff[:, :, 4]) / self.radius
        return torch.clamp(out.reshape(n, 15), -self.fastest, self.fastest)

    def _drive(self, commands):
        at = self.qpos[:, self.qadr]
        self.targets = torch.clamp(self.targets + commands * self.mjm.opt.timestep, at - self.ahead, at + self.ahead)
        # The plan's efforts, as the rule-based driver gives them (steering's is left out, as in Rapier).
        e = self.ref_effort[self.frame]                       # n, 3, 4: yaw, elbow, slide, drive
        known = torch.zeros(self.num_envs, 3, 5, device=self.device)
        known[:, :, 0:3] = e[:, :, 0:3]
        known[:, :, 4] = e[:, :, 3]
        self.ctrl[:, self.act] = known.reshape(-1, 15) + self.on_speed * commands + self.on_position * (self.targets - at)

    def step(self, actions):
        n = self.num_envs
        self.last_actions = self.actions
        self.actions = torch.clamp(actions, -3, 3)
        commands = self.commands(self.actions, self.qpos[:, self.qadr])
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
        self.last_pressing = self.pressing
        self.pressing = pressed / self.ticks
        self.episode_length_buf += 1
        keep = math.exp(-self.dt / WANDER)
        self.lean = keep * self.lean + math.sqrt(1 - keep * keep) * self._n(n, 2)

        truth = self._truth()
        r = truth["reading"]
        broken = ~torch.isfinite(self.qpos).all(-1) | ~torch.isfinite(self.qvel).all(-1)
        r = torch.nan_to_num(r)
        k = self.frame
        tilt = torch.maximum(r[:, 0].abs(), r[:, 1].abs())
        away = (truth["p"][:, :2] - self.ref_p[k, :2]).norm(dim=-1)
        astray = wrap(self.ref_yaw[k] - self._yaw(truth)).abs()
        landed = ((self.pressing > 5) & (self.ref_lift[k] > UP)).any(-1)
        low = truth["p"][:, 2] < self.ref_p[k, 2] - 0.15
        fallen = (tilt > FALLEN) | landed | self.scraping | broken | low | (away > LOST) | (astray > ASTRAY)
        # Why each robot fell, for looking into failures.
        self.why = {"tipped": tilt > FALLEN, "landed early": landed, "scraped": self.scraping.clone(), "broke": broken, "sank": low,
                    "lost its place": away > LOST, "turned astray": astray > ASTRAY}
        timeout = self.start + self.episode_length_buf >= self.length[self.lane] - 1
        reward = self._reward(r, truth, fallen, k, away, astray)
        # A robot whose simulation broke has fallen; what its terms came to doesn't count.
        reward = torch.where(torch.isfinite(reward), reward, torch.full_like(reward, -50.0 / 3))
        done = fallen | timeout
        if self.focus > 0:
            self.falls *= FADE
            self.spent *= FADE
            self.falls.index_add_(0, k // BIN, fallen.float())
            self.spent.index_add_(0, k // BIN, torch.ones_like(tilt))
        extras = {"time_outs": timeout & ~fallen, "log": self._log(r, truth, fallen, done, away)}
        if done.any():
            self.reset_where(done)
            truth = self._truth()
        self.obs = self._observe(truth)
        return self.obs, reward, done, extras

    def _reward(self, r, truth, fallen, k, away, astray):
        n = self.num_envs
        tilt2 = r[:, 0] ** 2 + r[:, 1] ** 2
        tip2 = r[:, 3] ** 2 + r[:, 4] ** 2
        off = truth["joints"].reshape(n, 3, 5)[:, :, :4] - self.ref_joints[k]
        off[:, :, 3] = wrap(off[:, :, 3])
        stand = torch.tensor([0.2, 0.2, 0.02, 1.0], device=self.device)
        air = torch.tensor([0.04, 0.04, 0.01, 1.0], device=self.device)
        joint_scale = torch.where(self.ref_planted[k][:, :, None], stand, air)
        pose = ((off / joint_scale) ** 2).sum((-1, -2))
        share = (self.force[:, self.act] / (self.strength * self.strong[:, None])).abs()
        effort = (share ** 2).sum(-1)
        arm_effort = (share.reshape(n, 3, 5)[:, :, :2] ** 2).sum((-1, -2))
        straining = (share >= 0.9).float().sum(-1)
        jerk = ((self.actions - self.last_actions) ** 2).sum(-1)
        # The hub's acceleration, other than what the plan has it doing: a smooth hub path.
        v = self.qvel[:, 0:2]
        k0, k1 = torch.maximum(k - 1, self.first_of[k]), self._later(k)
        planned = (self.ref_p[k1, :2] - 2 * self.ref_p[k, :2] + self.ref_p[k0, :2]) * RATE * RATE
        shaking = ((((v - self.last_v) * RATE) - planned) ** 2).sum(-1)
        self.last_v = v.clone()
        # Loads handed from wheel to wheel gently.
        handing = (((self.pressing - self.last_pressing) / 50) ** 2).sum(-1)
        terms = {
            "alive": torch.ones(n, device=self.device),
            "upright": torch.exp(-tilt2 / 0.03 ** 2),
            "track": 0.5 * torch.exp(-(away / 0.05) ** 2) + 0.25 * torch.exp(-(astray / 0.1) ** 2),
            "tipping": -0.05 * tip2,
            "smooth": -0.005 * shaking,
            "handing": -0.2 * handing,
            "pose": -0.02 * pose,
            "effort": -EFFORT * effort,
            "arm_effort": -ARM_EFFORT * arm_effort,
            "straining": -STRAIN * straining,
            "jerk": -JERK * jerk,
            "fallen": -50.0 * fallen.float(),
        }
        self.terms = terms
        return sum(terms.values()) * (1 / 3)

    def _log(self, r, truth, fallen, done, away):
        out = {f"/reward/{k}": v.mean() for k, v in self.terms.items()}
        out["/episode/fallen"] = fallen.float().mean()
        out["/state/tilt_deg"] = torch.rad2deg(torch.maximum(r[:, 0].abs(), r[:, 1].abs())).mean()
        out["/state/away_m"] = away.mean()
        out["/state/frame"] = self.frame.float().mean()
        return out
