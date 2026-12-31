"""A driver that learns basic exercises first (src/core/exercises.ts, tools/basics.ts), and sees where it is going.

As Pirouette, but:
- it sees the next two seconds of the plan, not half a second of which wheels are down: where the hub goes, how fast, how far it
  turns, and where every wheel should be; and the goal: the speed, direction and turning to leave with, and when;
- it sees which way each wheel points. Its other senses only say how far each joint is off the plan, so standing still it couldn't
  tell whether to drive forwards or back to catch itself: it did 77% of lifts with the wheels one way round, 27% the other;
- it feels how hard the arms' motors are working, as their controllers would know: without that it can't tell that its legs are
  pushing against each other through the floor;
- it is rewarded for steadiness: the plan's speed kept, little rocking, no shaking;
- asking for more than the motors are given costs something. Before, corrections beyond the limit were free, and the driver
  ended with one leg's arm always at the limit, unable to correct anything with it;
- a lifted leg may swing as a counterweight in the middle of its time in the air. It is only held close to the plan as it
  leaves the ground and comes down, where a swinging wheel would miss its place. The swing's cost is the motors' effort, as for
  any other movement.
"""
import torch
import numpy as np

from dervish.balance import REAL, EFFORT, JERK, ARM_EFFORT, STRAIN, wrap
from dervish.pirouette import RATE, Pirouette
from dervish.robot import MODELS
from tensordict import TensorDict

# Frames ahead at which it sees the plan: an eighth of a second to two seconds.
LOOK = (15, 30, 60, 120, 240)
# Corrections past this cost; at 3 they are cut off.
FREE = 1.5
# A lifted leg is held close for this long after leaving the ground and before landing, s, then let go over the next LOOSEN.
HOLD_CLOSE, LOOSEN = 0.15, 0.3
# Rewards are scaled so that their sum over the horizon stays about as large as before.
SCALED = 0.1
# Error in a motor's sensed torque, as a share of its strength (currentNoise in sensing.ts).
CURRENT_NOISE = 0.02
# Penalty for arm effort beyond the plan's, squared, as a share of strength.
FIGHTING = 2.0


class Follower(Pirouette):
    scales, lifted_arms = torch.tensor([0.25, 0.25, 0.1, 4.0, 0.5]), 0.5
    # As the models were, wheels creep sideways under load and let legs that push against each other relax. In Rapier they
    # don't: a driver lifting a wheel while rolling had an arm near full strength 40% of the time there, 2% here. With this, 37%.
    grip = 10.0
    # Cost of a wheel off its place where there is little room; 0 for none.
    crowding = 0.06

    def __init__(self, **kw):
        self.raw = None
        super().__init__(**kw)

    def _more(self, ref, lanes, frames):
        dev = self.device
        t = lambda a, dtype=torch.float32: torch.as_tensor(np.asarray(a), dtype=dtype, device=dev)
        kin = self.meta["kinematics"]
        self.mounts = t(kin["mounts"])
        A = t(kin["mounts"]) + self.ref_yaw[:, None] + self.ref_joints[:, :, 0]
        O = A + self.ref_joints[:, :, 1]
        m = t(kin["mounts"]) + self.ref_yaw[:, None]
        hip, thigh, fore = kin["hipRadius"], kin["thigh"], kin["forearm"]
        # Where each wheel is from the hub, in the world's axes, and how far below it.
        self.ref_wheels = torch.stack([hip * torch.cos(m) + thigh * torch.cos(A) + fore * torch.cos(O),
                                       hip * torch.sin(m) + thigh * torch.sin(A) + fore * torch.sin(O), 0.3 - self.ref_joints[:, :, 2]], -1)
        k1 = torch.minimum(torch.arange(self.frames, device=dev) + 1, self.end_of)
        self.ref_v = (self.ref_p[k1] - self.ref_p)[:, :2] * RATE
        last = k1 == torch.arange(self.frames, device=dev)
        self.ref_v[last] = self.ref_v[last.nonzero().squeeze(-1) - 1]
        self.exit_at = self.offset + t([x["exit"]["frame"] for x in lanes], torch.long)
        self.exit_v = t([x["exit"]["velocity"] for x in lanes])
        self.exit_turning = t([x["exit"]["turning"] for x in lanes])
        self.exit_bending = t([x["exit"].get("bending", 0.0) for x in lanes])
        # How little room each leg has (tools/basics.ts), from 0 at 35 mm or more to 1 at 10 mm.
        room = np.fromfile(MODELS / ref["heights"]["file"].replace("-heights", "-room"), dtype=np.uint8).reshape(-1, 3)
        sizes = [len(x["frames"]) for x in ref["lanes"]]
        assert len(room) == sum(sizes), "room doesn't match the exercises: npm run basics"
        at = np.cumsum([0] + sizes)
        where = {id(x): i for i, x in enumerate(ref["lanes"])}
        self.tight = ((35 - t(np.concatenate([room[at[where[id(x)]]:at[where[id(x)] + 1]] for x in lanes]))) / 25).clamp(0, 1)
        # How free each lifted leg is, 0 to 1, by how long since it left the ground and until it lands.
        up = (~self.ref_planted).cpu().numpy()
        free = np.zeros(up.shape, dtype=np.float32)
        starts = self.offset.tolist() + [self.frames]
        for a, b in zip(starts, starts[1:]):
            for leg in range(3):
                since = 0
                before = np.zeros(b - a)
                after = np.zeros(b - a)
                for i in range(b - a):
                    since = since + 1 if up[a + i, leg] else 0
                    before[i] = since
                since = 0
                for i in range(b - a - 1, -1, -1):
                    since = since + 1 if up[a + i, leg] else 0
                    after[i] = since
                free[a:b, leg] = np.clip((np.minimum(before, after) / RATE - HOLD_CLOSE) / LOOSEN, 0, 1)
        self.ref_free = t(free)

    def step(self, actions):
        self.raw = actions
        return super().step(actions)

    def _turn(self, yaw, v):
        """World to body axes, for n, ..., 2."""
        c, s = (f(yaw).reshape(-1, *[1] * (v.dim() - 2)) for f in (torch.cos, torch.sin))
        return torch.stack([c * v[..., 0] + s * v[..., 1], -s * v[..., 0] + c * v[..., 1]], -1)

    def _observe(self, truth):
        seen = super()._observe(truth)
        n = self.num_envs
        actor = seen["policy"]
        # The parent's: 54 of its own senses and actions, 9 of which wheels are down soon, then the plan's speed and place (6),
        # and the ground (27).
        yaw = truth["reading"][:, 2]
        k = self.frame
        parts = [actor[:, :54], self.ref_planted[k].float(), actor[:, 63:69]]
        for a in LOOK:
            j = self._later(k, a)
            # Past the end of the exercise, the plan goes on as it was going. When it seemed to stop there instead, the driver
            # bolted in the last half second.
            over = (k + a - self.end_of[k]).clamp(min=0).float() / RATE
            v, w = self.ref_v[j], (self.ref_yaw[j] - self.ref_yaw[(j - 1).clamp(min=0)]) * RATE
            on = w * over
            bent = self.exit_bending[self.lane] * over
            far = over * torch.sinc(bent / (2 * torch.pi))
            wheels = self.ref_wheels[j]
            wheels = torch.cat([self._turn(-on, wheels[..., :2]), wheels[..., 2:]], -1)
            parts += [self.ref_planted[j].float(), self._turn(yaw, self.ref_p[j, :2] - self.ref_p[k, :2] + far[:, None] * self._turn(-bent / 2, v)),
                      (self.ref_yaw[j] - self.ref_yaw[k] + on)[:, None], self._turn(yaw, self._turn(-bent, v)), torch.cat([self._turn(yaw, wheels[..., :2]), wheels[..., 2:]], -1).reshape(n, 9)]
        out = self.exit_at[self.lane]
        wheels = self.ref_wheels[out]
        left = ((out - k).float() / RATE).clamp(0, 4) / 4
        parts += [self._turn(yaw, self.exit_v[self.lane]), self.exit_turning[self.lane][:, None], left[:, None],
                  torch.cat([self._turn(yaw, wheels[..., :2]), wheels[..., 2:]], -1).reshape(n, 9)]
        # Which way each wheel rolls, from the body, by the joints as measured (as far off the plan as it senses).
        joints = actor[:, 21:33].reshape(n, 3, 4) + self.ref_joints[k]
        points = self.mounts + joints[:, :, 0] + joints[:, :, 1] + joints[:, :, 3]
        parts += [torch.stack([torch.cos(points), torch.sin(points)], -1).reshape(n, 6)]
        # How hard the arms' motors are working, as shares of their nominal strength.
        arms = self.act.reshape(3, 5)[:, :2]
        working = self.force[:, arms] / self.strength.reshape(3, 5)[:, :2]
        noise = self.sense["encoderNoise"] / REAL["encoderNoise"] * CURRENT_NOISE
        parts.append(working.reshape(n, 6) + noise[:, None] * self._n(n, 6))
        parts.append(actor[:, 69:])
        actor2 = torch.cat(parts, -1)
        return TensorDict({"policy": actor2, "critic": torch.cat([actor2, seen["critic"][:, actor.shape[1]:]], -1)}, batch_size=[n])

    def _crowded(self, k):
        """How far each leg's wheel is from where the plan has it, seen from above, where the plan passes close to something: a cost.
        The shin and fork stand over the wheel. Plans leave 8 to 18 mm beside steps, and touching ends a run."""
        off = (self.xpos[:, self.wheel_ids, :2] - self.ref_p[k, None, :2] - self.ref_wheels[k][:, :, :2]).square().sum(-1)
        return (self.tight[k] * (off / 0.012 ** 2).clamp(max=9)).sum(-1)

    def _reward(self, r, truth, fallen, k, away, astray):
        n = self.num_envs
        tilt2 = r[:, 0] ** 2 + r[:, 1] ** 2
        tip2 = r[:, 3] ** 2 + r[:, 4] ** 2
        off = truth["joints"].reshape(n, 3, 5)[:, :, :4] - self.ref_joints[k]
        off[:, :, 3] = wrap(off[:, :, 3])
        stand = torch.tensor([0.2, 0.2, 0.02, 1.0], device=self.device)
        close = torch.tensor([0.04, 0.04, 0.01, 1.0], device=self.device)
        loose = torch.tensor([0.4, 0.4, 0.05, 2.0], device=self.device)
        free = self.ref_free[k][:, :, None]
        scale = torch.where(self.ref_planted[k][:, :, None], stand, close + (loose - close) * free)
        pose = ((off / scale) ** 2).sum((-1, -2)).clamp(max=100)
        share = (self.force[:, self.act] / (self.strength * self.strong[:, None])).abs()
        # Arm effort the plan doesn't ask for: mostly standing legs pushing against each other through the floor. MuJoCo's wheels
        # give way to it a little; Rapier's, and real ones, grip.
        arms = self.act.reshape(3, 5)[:, :2]
        beyond = (self.force[:, arms] - self.ref_effort[k][:, :, :2]) / self.strength.reshape(3, 5)[:, :2]
        jerk = ((self.actions - self.last_actions) ** 2).sum(-1)
        v = self.qvel[:, 0:2]
        k0, k1 = torch.maximum(k - 1, self.first_of[k]), self._later(k)
        planned = (self.ref_p[k1, :2] - 2 * self.ref_p[k, :2] + self.ref_p[k0, :2]) * RATE * RATE
        shaking = ((((v - self.last_v) * RATE) - planned) ** 2).sum(-1)
        self.last_v = v.clone()
        # The hub's height off the plan's. Without a cost it crouched by 10 to 25 mm, and raised wheels touched the floor.
        low = self.qpos[:, 2] - self.ref_p[k, 2]
        pace = ((v - self.ref_v[k]) ** 2).sum(-1)
        handing = (((self.pressing - self.last_pressing) / 50) ** 2).sum(-1)
        over = torch.relu(self.raw.abs() - FREE).square().sum(-1).clamp(max=200)
        self.steady = {"shaking": shaking, "tipping": tip2, "pace": pace}
        self.terms = {
            "alive": torch.ones(n, device=self.device),
            "upright": torch.exp(-tilt2 / 0.02 ** 2),
            "track": 0.4 * torch.exp(-(away / 0.03) ** 2) + 0.3 * torch.exp(-(away / 0.1) ** 2) + 0.3 * torch.exp(-(astray / 0.06) ** 2),
            "pace": 0.5 * torch.exp(-pace / 0.06 ** 2),
            "height": 0.5 * torch.exp(-(low / 0.008) ** 2) - 0.03 * (low / 0.01).square().clamp(max=25),
            "tipping": -2.0 * tip2.clamp(max=5),
            "smooth": -0.02 * shaking.clamp(max=500),
            "handing": -0.2 * handing,
            "pose": -0.02 * pose,
            "crowded": -self.crowding * self._crowded(k),
            "effort": -EFFORT * (share ** 2).sum(-1),
            "arm_effort": -ARM_EFFORT * (share.reshape(n, 3, 5)[:, :, :2] ** 2).sum((-1, -2)),
            "fighting": -FIGHTING * (beyond ** 2).sum((-1, -2)),
            "straining": -STRAIN * (share >= 0.9).float().sum(-1),
            "jerk": -JERK * jerk,
            "over": -0.05 * over,
            "fallen": -100.0 * fallen.float(),
        }
        return sum(self.terms.values()) * SCALED
