"""Give in the arms and shin, as physics-sim.ts models it (compliance() and flexes()), for many robots at once.

The model (tools/mjcf.ts, the -flex files) hangs each carriage from its forearm on three joints with no springs: it drops,
and the shin tilts about x and then y. Here they are pulled back as hard as beam theory says the arms, their bearings, the
shin and its guide would hold them, for the arms' pose at that moment: bending and twisting of both arms, tilt of the hip and
elbow bearings, bending of the shin and tilt of its guide, with play if wanted. The motors' encoders see none of it.
"""
import math

import torch

# Simpson's rule is exact here: the moments vary linearly along each arm.
SIMPSON = ((0.0, 1 / 6), (0.5, 4 / 6), (1.0, 1 / 6))


def dot(a, b):
    return (a * b).sum(-1)


def unit(v):
    return v / v.norm(dim=-1, keepdim=True).clamp(min=1e-9)


def compliance(hip, knee, ankle, axes, reach, arm_up, arm_twist, shin_up, joint_k, guide_k):
    """How far the carriage drops and the shin tilts about x and y for a unit push up and unit turns: (..., 3, 3).

    Points (..., 3) in world terms, `axes` (..., 3, 3) the forearm's x, y, z as rows, `reach` how far the shin hangs (m).
    Stiffnesses are (...) tensors or numbers.
    """
    x, y, z = axes[..., 0, :], axes[..., 1, :], axes[..., 2, :]
    C = torch.zeros(*hip.shape[:-1], 3, 3, dtype=hip.dtype, device=hip.device)

    def moments(p):
        # The moment at p from each unit load at the ankle: a push along z, and turns about x and y. (..., 3 loads, 3)
        return torch.stack([torch.cross(ankle - p, z, dim=-1), x, y], -2)

    def add(m, axis, w):
        a = dot(m, axis[..., None, :])
        return a[..., :, None] * a[..., None, :] * w[..., None, None]

    for a, b in ((hip, knee), (knee, ankle)):
        length = (b - a).norm(dim=-1)
        along = (b - a) / length[..., None].clamp(min=1e-9)
        across = unit(torch.cross(z, along, dim=-1))
        for s, w in SIMPSON:
            m = moments(a + (b - a) * s)
            C = C + add(m, across, w * length / arm_up) + add(m, along, w * length / arm_twist)
    for p in (hip, knee):
        m = moments(p)
        for axis in (x, y):
            C = C + add(m, axis, torch.ones_like(reach) / joint_k)
    shin = reach / (3 * shin_up) + 1 / guide_k
    C[..., 1, 1] += shin
    C[..., 2, 2] += shin
    return C


class Springs:
    """The flexing joints of every robot's legs, and the forces that hold them.

    `stiff` scales every stiffness (arms, bearings, shin, guide) per robot; `play` is each robot's play in the arm bearings and
    the guide, rad (the whole gap), or None for the drafted parts'.
    """

    def __init__(self, mjm, meta, device, n):
        import mujoco
        legs = meta["legs"]
        jid = lambda name: mujoco.mj_name2id(mjm, mujoco.mjtObj.mjOBJ_JOINT, name)
        bid = lambda name: mujoco.mj_name2id(mjm, mujoco.mjtObj.mjOBJ_BODY, name)
        t = lambda v, dtype=torch.long: torch.tensor(v, dtype=dtype, device=device)
        self.qadr = t([[mjm.jnt_qposadr[jid(f"{j}{k}")] for j in ("drop", "tiltx", "tilty")] for k in range(legs)])
        self.vadr = t([[mjm.jnt_dofadr[jid(f"{j}{k}")] for j in ("drop", "tiltx", "tilty")] for k in range(legs)])
        self.slide = t([mjm.jnt_qposadr[jid(f"slide{k}")] for k in range(legs)])
        self.thigh, self.forearm = (t([bid(f"{b}{k}") for k in range(legs)]) for b in ("thigh", "forearm"))
        carriage = [bid(f"carriage{k}") for k in range(legs)]
        # Where the arm ends, in the forearm's own axes: the carriage's place on it.
        self.ankle = t([mjm.body_pos[c].tolist() for c in carriage], torch.float32)
        f = meta["flex"]
        self.arm_up, self.arm_twist, self.shin_up = f["arm"]["up"], f["arm"]["twist"], f["shin"]["up"]
        self.joint_k, self.guide_k = f["joint"]["stiffness"], f["guide"]["stiffness"]
        self.damping = f["damping"]
        m = meta["mass"]
        self.drop_mass = m["carriage"] + m["shin"] + m["wheel"]
        self.tilt_mass = m["shin"] / 3 + m["wheel"]
        z = lambda: torch.zeros(n, device=device)
        self.stiff = torch.ones(n, device=device)
        self.joint_play = torch.full((n,), float(f["joint"]["play"]), device=device)
        self.guide_play = torch.full((n,), float(f["guide"]["play"]), device=device)
        self.K = torch.zeros(n, legs, 3, 3, device=device)
        self.gaps = torch.zeros(n, legs, 3, device=device)
        self.heavy = torch.zeros(n, legs, 3, device=device)

    def update(self, qpos, xpos, R):
        """Stiffness for the pose now; once a control step is often enough, as the arms move slowly next to the ringing.
        `R`: each forearm's rotation, (n, legs, 3, 3), its columns the forearm's axes in world terms."""
        n = qpos.shape[0]
        hip, knee = xpos[:, self.thigh], xpos[:, self.forearm]
        ankle = knee + torch.einsum("nkij,kj->nki", R, self.ankle)
        axes = R.transpose(-1, -2)
        reach = qpos[:, self.slide].clamp(min=0.1)
        s = self.stiff[:, None]
        C = compliance(hip, knee, ankle, axes, reach, self.arm_up * s, self.arm_twist * s, self.shin_up * s, self.joint_k * s, self.guide_k * s)
        self.K = torch.linalg.inv(C)
        away = (ankle - hip)[..., :2].norm(dim=-1) + (ankle - knee)[..., :2].norm(dim=-1)
        jp, gp = self.joint_play[:, None], self.guide_play[:, None]
        tilt_gap = (jp + gp / 2).expand_as(away)
        self.gaps = torch.stack([jp * away / 2, tilt_gap, tilt_gap], -1)
        tilt = self.tilt_mass * reach ** 2
        self.heavy = torch.stack([torch.full_like(tilt, self.drop_mass), tilt, tilt], -1)

    def forces(self, qpos, qvel):
        """Generalised forces on the flexing joints: (n, legs, 3), for qfrc_applied at `vadr`."""
        q, rate = qpos[:, self.qadr], qvel[:, self.vadr]
        stretch = torch.where(q.abs() <= self.gaps, torch.zeros_like(q), q - torch.sign(q) * self.gaps)
        f = -torch.einsum("nkij,nkj->nki", self.K, stretch)
        diag = torch.diagonal(self.K, dim1=-2, dim2=-1)
        damp = 2 * self.damping * torch.sqrt(diag.clamp(min=0) * self.heavy) * rate
        return f - torch.where(stretch != 0, damp, torch.zeros_like(damp))


def fastest(springs: Springs):
    """The fastest ringing now, Hz, to check the time step is short enough."""
    diag = torch.diagonal(springs.K, dim1=-2, dim2=-1)
    return (torch.sqrt(diag / springs.heavy) / (2 * math.pi)).max().item()
