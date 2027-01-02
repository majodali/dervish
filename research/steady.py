"""How steady could the hub be? Starts from the planner's crossings (research/steady-cases.ts) and looks for the legs' motion that lets
the hub go straight at a constant speed: the hub comes first, and the wheels' paths, the turning and the timing of each lift fit around it.

  training/.venv/bin/python research/steady.py cases.json out.json --only "4 risers 197 by 254 mm" [--speeds 0.1,0.15,0.2] [--wide 3]

Held to, as costs that grow steeply past a tolerance: balance with momentum (as src/core/dynamics.ts has it), joint limits, half the motors'
top speeds, rolling without slipping sideways, wheels on their own treads and clear of edges, and room between the arms. What is left over is
the hub's acceleration, which is what this measures. research/steady-check.ts checks the results with the planner's own collision checks.
"""
import argparse
import json
import time
import torch

dev = "cuda"
G = 9.81
CLEAR, LIFT = 0.012, 0.02     # room between a wheel and a step's face, and above its edge, m


def basis(n, k):
    """Cubic B-splines: n samples, about k between knots."""
    m = max(4, round(n / k))
    u = torch.linspace(0, m, n, dtype=torch.float64).clamp(max=m - 1e-9)
    i = u.floor().long()
    f = u - i
    w = torch.stack([(1 - f) ** 3, 3 * f ** 3 - 6 * f ** 2 + 4, -3 * f ** 3 + 3 * f ** 2 + 3 * f + 1, f ** 3], -1) / 6
    B = torch.zeros(n, m + 3, dtype=torch.float64)
    B.scatter_(1, i[:, None] + torch.arange(4)[None], w)
    return B


def fit(B, x):
    """Spline coefficients nearest to x [..., n, c] (least squares)."""
    return torch.linalg.solve(B.T @ B + 1e-9 * torch.eye(B.shape[1], dtype=B.dtype), B.T @ x)


class Problem:
    def __init__(self, design, case, speeds, cares, wide, knots):
        t = lambda a: torch.tensor(a, dtype=torch.float64)
        self.d, self.case, self.wide = design, case, wide
        hub, yaw, joints, feet = t(case["hub"]), t(case["yaw"]), t(case["joints"]), t(case["feet"])
        heading = t(case["heading"])
        self.n = n = len(hub)
        self.planted = torch.tensor(case["planted"], device=dev)                # n, 3
        self.length = (hub[-1] - hub[0])[:2].norm().item()
        # Each batch member: a speed, and how much the hub matters against everything else.
        tries = len(cares)
        self.care = torch.tensor(cares, device=dev).repeat(len(speeds))[:, None]
        self.speed = t(speeds).repeat_interleave(tries).to(dev)
        b = len(self.speed)
        # The hub's progress is the sample number in the plan (evenly spaced along the path), which sets the timing to start with.
        # Roll at a multiple of half a turn: a wheel's heading and its opposite are the same wheel rolling backwards.
        h = heading.clone()
        for leg in range(3):
            for i in range(1, n):
                h[i, leg] = h[i - 1, leg] + torch.remainder(heading[i, leg] - h[i - 1, leg] + torch.pi / 2, torch.pi) - torch.pi / 2
        self.B, self.Bh, self.Bt = (basis(n, k).to(dev).float() for k in knots)
        B, Bh, Bt = (q.cpu().double() for q in (self.B, self.Bh, self.Bt))
        one = lambda c: c[None].repeat(b, *([1] * c.dim())).to(dev).float()
        zero = lambda c: torch.zeros_like(c)
        self.v = {
            "arms": one(fit(B, joints[:, :, :2].reshape(n, 6))),
            "steer": one(fit(B, h)),
            "hub": one(fit(Bh, torch.cat([hub, yaw[:, None]], -1))),
            "pace": zero(one(torch.zeros(Bt.shape[1], 1, dtype=torch.float64))),
            "air": zero(one(torch.zeros(B.shape[1], 3, dtype=torch.float64))),
        }
        for v in self.v.values():
            v.requires_grad_(True)
        self.foot_z = feet[:, :, 2].to(dev).float()
        # How far through its swing each lifted wheel is, to change heights only in between.
        bump = torch.zeros(n, 3)
        for leg in range(3):
            up = (~self.planted[:, leg]).cpu().tolist()
            i = 0
            while i < n:
                if up[i]:
                    j = i
                    while j < n and up[j]:
                        j += 1
                    for k in range(i, j):
                        bump[k, leg] = torch.sin(torch.tensor(torch.pi * (k - i + 1) / (j - i + 1))) ** 2
                    i = j
                i += 1
        self.bump = bump.to(dev)
        self.solids = [(a, min(c, 50.0), top) for a, c, top in case["solids"]]
        # Which side of each solid a standing wheel is on, or on top: from the plan.
        self.side = []
        for a, c, top in self.solids:
            z, fx = self.foot_z, feet[:, :, 0].to(dev).float()
            self.side.append((z < top - 1e-3, fx < (a + c) / 2 if c < 40 else torch.ones_like(fx, dtype=torch.bool), (z - top).abs() < 1e-3))

    def motion(self):
        v, d = self.v, self.d
        q = self.B @ v["arms"]
        b = q.shape[0]
        q = q.reshape(b, self.n, 3, 2)
        hub = self.Bh @ v["hub"]
        steer = self.B @ v["steer"]
        pace = (self.Bt @ v["pace"])[..., 0]
        gap = torch.exp(1.5 * torch.tanh(pace))
        gap = (gap[:, 1:] + gap[:, :-1]) / 2
        dt = gap / gap.sum(-1, keepdim=True) * (self.length / self.speed[:, None].float())
        p, yaw = hub[..., :3], hub[..., 3]
        mount = torch.arange(3, device=dev) * 2 * torch.pi / 3
        m = yaw[..., None] + mount
        A = m + q[..., 0]
        O = A + q[..., 1]
        dirn = lambda a: torch.stack([torch.cos(a), torch.sin(a)], -1)
        hip = p[:, :, None, :2] + d["hipRadius"] * dirn(m)
        knee = hip + d["thigh"] * dirn(A)
        end = knee + d["forearm"] * dirn(O)
        z = self.foot_z + self.bump * 0.3 * torch.tanh((self.B @ v["air"]))
        return dict(q=q, p=p, yaw=yaw, steer=steer, dt=dt, hip=hip, knee=knee, end=end, z=z, hipm=m)

    @staticmethod
    def rate(x, dt):
        """Between samples."""
        return (x[:, 1:] - x[:, :-1]) / dt.reshape(*dt.shape, *([1] * (x.dim() - 2)))

    @classmethod
    def bend(cls, x, dt):
        r = cls.rate(x, dt)
        mid = (dt[:, 1:] + dt[:, :-1]) / 2
        return (r[:, 1:] - r[:, :-1]) / mid.reshape(*mid.shape, *([1] * (x.dim() - 2)))

    def masses(self, s):
        d, mass = self.d, self.d["mass"]
        b, n = s["yaw"].shape
        hz = s["p"][..., 2][:, :, None].expand(b, n, 3)
        at = lambda xy, z: torch.cat([xy, z[..., None]], -1)
        axle = s["z"] + d["wheelRadius"]
        hip, knee, end, foot = at(s["hip"], hz), at(s["knee"], hz), at(s["end"], hz), at(s["end"], axle)
        pts, ms = [], []
        def rod(m, a, c):
            pts.extend([a, (a + c) / 2, c])
            ms.extend([m / 6, m * 2 / 3, m / 6])
        rod(mass["thigh"], hip, knee)
        rod(mass["forearm"], knee, end)
        rod(mass["shin"], end, foot)
        pts.extend([knee, end, foot])
        ms.extend([mass["elbow"], mass["carriage"], mass["wheel"]])
        P = torch.stack(pts, 3).reshape(b, n, -1, 3)
        M = torch.tensor(ms, device=dev).repeat(3)
        # The hub as a point and its turning inertia.
        P = torch.cat([P, s["p"][:, :, None]], 2)
        return P, torch.cat([M, torch.tensor([mass["hub"]], device=dev)])

    def costs(self, s, weigh):
        d = self.d
        dt, q = s["dt"], s["q"]
        relu = torch.relu
        c = {}
        foot = s["end"]
        pl = self.planted.float()
        # --- balance
        P, M = self.masses(s)
        acc = self.bend(P, dt)                                                   # b, n-2, k, 3
        F = M[None, None, :, None] * (acc + torch.tensor([0, 0, G], device=dev))
        at = P[:, 1:-1]
        force = F.sum(2)
        ground = (s["z"][:, 1:-1] * pl[1:-1]).sum(-1) / pl[1:-1].sum(-1)
        r = at - torch.cat([torch.zeros_like(s["p"][:, 1:-1, :2]), ground[..., None]], -1)[:, :, None]
        # Where the ground's push must pass, at the height of the mean contact; wheels at other heights are put right along the push.
        mx = (r[..., 1] * F[..., 2] - r[..., 2] * F[..., 1]).sum(2)
        my = (r[..., 2] * F[..., 0] - r[..., 0] * F[..., 2]).sum(2)
        zmp = torch.stack([-my, mx], -1) / force[..., 2:3]
        lean = force[..., :2] / force[..., 2:3]
        f = foot[:, 1:-1] - lean[:, :, None] * (s["z"][:, 1:-1] - ground[..., None])[..., None]
        two, three, inside = 0, 0, []
        miss = torch.zeros_like(force[..., 0])
        share_off = torch.zeros_like(miss)
        for i, j, k in ((0, 1, 2), (1, 2, 0), (2, 0, 1)):
            a, e = f[:, :, i], f[:, :, j]
            along = e - a
            size = along.norm(dim=-1).clamp(min=1e-3)
            side = (along[..., 0] * (zmp - a)[..., 1] - along[..., 1] * (zmp - a)[..., 0]) / size
            share = ((zmp - a) * along).sum(-1) / size ** 2
            only = (self.planted[1:-1, i] & self.planted[1:-1, j] & ~self.planted[1:-1, k]).float()
            miss = miss + only * side
            share_off = share_off + only * (relu(0.2 - share) + relu(share - 0.8))
            all3 = self.planted[1:-1].all(-1).float()
            inside.append(all3 * relu(0.006 - side))
        c["balance"] = (miss / 0.002) ** 2 + (share_off / 0.03) ** 2 + sum((v / 0.003) ** 2 for v in inside)
        self.miss = miss.abs() + sum(relu(v - 0.006) for v in inside)
        # --- joints
        yawlim, el = d["limits"]["yaw"], d["limits"]["elbow"]
        slide = s["p"][..., 2:3] - s["z"] - d["wheelRadius"]
        sl = d["limits"]["slide"]
        over = lambda v, lo, hi, tol: ((relu(lo - v) + relu(v - hi)) / tol) ** 2
        c["limits"] = (over(q[..., 0], yawlim[0] + 0.05, yawlim[1] - 0.05, 0.02) + over(q[..., 1], el[0] + 0.05, el[1] - 0.05, 0.02) + over(slide, sl[0] + 0.006, sl[1] - 0.006, 0.003)).sum(-1)
        qv, sv = self.rate(q, dt), self.rate(slide, dt)
        turn = self.rate(s["steer"] - s["yaw"][..., None] - q.sum(-1), dt)
        c["speeds"] = (over(qv, -3.1, 3.1, 0.15).sum((-1, -2)) + (over(sv, -0.74, 0.74, 0.04) + over(turn, -9.2, 9.2, 0.5)).sum(-1))
        self.fastest = (qv.detach().abs().amax((-1, -2, -3)), sv.detach().abs().amax((-1, -2)))
        c["effort"] = 0.02 * (self.bend(q, dt) / 6).square().sum((-1, -2)) + 0.02 * (self.bend(slide, dt) / 2).square().sum(-1)
        # --- rolling: no slip across the wheel
        mid = (s["steer"][:, 1:] + s["steer"][:, :-1]) / 2
        v = self.rate(foot, dt)
        across = -torch.sin(mid) * v[..., 0] + torch.cos(mid) * v[..., 1]
        both = pl[1:] * pl[:-1]
        c["slip"] = ((across * both) / 0.004).square().sum(-1)
        self.slip = (across * both).abs()
        c["steering"] = 0.01 * (self.bend(s["steer"], dt) / 30).square().sum(-1)
        # --- steps: wheels clear of every solid, standing ones on their own level
        R, W = d["wheelRadius"], d["wheelWidth"] / 2
        reach = R * torch.cos(s["steer"]).abs() + W * torch.sin(s["steer"]).abs()
        reach = torch.maximum(reach, torch.tensor(0.03, device=dev))             # the shin's housing and fork
        x, z = foot[..., 0], s["z"]
        edge = 0
        for (a, e, top), (below, before, on) in zip(self.solids, self.side):
            stand = self.planted[None] * below[None]
            inx = torch.where(before[None], x + reach + CLEAR - a, e - (x - reach - CLEAR))
            edge = edge + stand * (relu(inx) / 0.002) ** 2
            edge = edge + self.planted[None] * on[None] * ((relu(a + 0.012 - x) + relu(x - e + 0.012)) / 0.002) ** 2
            fly = (~self.planted[None]).float()
            # Nearer landing or leaving, a wheel may be lower than LIFT over the level it goes to or comes from.
            need = top + LIFT * self.bump - z
            pen = torch.minimum(relu(need), relu(torch.minimum(x + reach + CLEAR - a, e - (x - reach - CLEAR))))
            edge = edge + fly * (pen / 0.003) ** 2
        c["edges"] = edge.sum(-1) if torch.is_tensor(edge) else torch.zeros_like(x[..., 0])
        c["edges"] = c["edges"] + (relu(-z) / 0.0005).square().sum(-1) + (relu(foot[..., 1].amax(-1) - foot[..., 1].amin(-1) - self.wide) / 0.01).square()
        c["width"] = (relu(foot[..., 1].abs() - self.wide / 2) / 0.005).square().sum(-1)
        # --- arms apart
        line = lambda a, e, k: a[..., None, :] + (e - a)[..., None, :] * torch.linspace(0, 1, k, device=dev)[:, None]
        pts = torch.cat([line(s["hip"], s["knee"], 6)[..., 2:, :], line(s["knee"], s["end"], 7)[..., 1:, :]], -2)   # 4 along the thigh, the last the elbow; 6 along the forearm, the last the carriage
        rad = torch.tensor([0.018, 0.018, 0.018, 0.03, 0.018, 0.018, 0.018, 0.018, 0.018, 0.03], device=dev)
        apart = 0
        for i, j in ((0, 1), (1, 2), (2, 0)):
            gap = ((pts[:, :, i, :, None] - pts[:, :, j, None, :]).square().sum(-1) + 1e-8).sqrt() - rad[:, None] - rad[None]
            apart = apart + (relu(0.014 - gap) / 0.004).square().sum((-1, -2))
        hubgap = (pts[..., 4:, :] - s["p"][:, :, None, None, :2]).norm(dim=-1) - rad[4:] - d["hubRadius"]
        wheelgap = 0
        for i, j in ((0, 1), (1, 2), (2, 0)):
            wheelgap = wheelgap + (relu(0.135 - (foot[:, :, i] - foot[:, :, j]).norm(dim=-1)) / 0.004).square()
        c["apart"] = apart + (relu(0.01 - hubgap) / 0.004).square().sum((-1, -2)) + wheelgap
        # --- the hub: what it is all for
        a = self.bend(s["p"], dt)
        self.acc = a
        c["hub"] = weigh * (a / 0.05).square().sum(-1)
        c["turning"] = 0.02 * weigh * (self.bend(s["yaw"][..., None], dt)[..., 0] / 0.3).square()
        # At the mean speed along the line, and facing wherever it likes.
        return c


def solve(design, case, speeds, cares, wide, steps, report, knots, sharp):
    pr = Problem(design, case, speeds, cares, wide, knots)
    scale = {"arms": 1.0, "steer": 2.0, "hub": 0.3, "pace": 1.0, "air": 1.0}
    opt = torch.optim.Adam([{"params": [v], "lr": 0.004 * scale[k], "scale": scale[k]} for k, v in pr.v.items()], betas=(0.9, 0.99))
    for i in range(steps):
        f = i / steps
        lr = 0.006 * min(1, i / 50) * (1 if f < 0.5 else 0.5 * (1 + torch.cos(torch.tensor((f - 0.5) * 2 * torch.pi)).item()) + 0.004)
        for g in opt.param_groups:
            g["lr"] = lr * g["scale"]
        s = pr.motion()
        c = pr.costs(s, pr.care)
        # Past their tolerance costs grow in a straight line, so that one bad moment doesn't drown the rest.
        soft = lambda v: torch.sqrt(1 + v) * 2 - 2 + sharp * v
        # Each sample counts for the time it lasts, all alike in the sum.
        total = sum((soft(v) if k not in ("hub", "turning", "effort", "steering") else v).mean(-1) for k, v in c.items())
        opt.zero_grad()
        total.sum().backward()
        opt.step()
        if report and i % (steps // 6) == 0:
            print(i, " ".join(f"{k} {v.mean(-1)[0].item():.2f}" for k, v in c.items()), flush=True)
    with torch.no_grad():
        s = pr.motion()
        c = pr.costs(s, pr.care)
    return pr, s, c


def main():
    p = argparse.ArgumentParser()
    p.add_argument("cases")
    p.add_argument("out")
    p.add_argument("--only", default="")
    p.add_argument("--speeds", default="0.12,0.2,0.3")
    p.add_argument("--cares", default="0.5,0.1,0.02", help="how much the hub's steadiness counts; the steadiest result that keeps every limit is reported")
    p.add_argument("--wide", type=float, default=3.0)
    p.add_argument("--steps", type=int, default=1500)
    p.add_argument("--knots", default="4,8,12", help="samples between knots of the legs', hub's and timing's splines")
    p.add_argument("--sharp", type=float, default=0.1, help="how much more brief, large misses count")
    p.add_argument("--report", action="store_true")
    a = p.parse_args()
    data = json.load(open(a.cases))
    speeds = [float(v) for v in a.speeds.split(",")]
    cares = [float(v) for v in a.cares.split(",")]
    results = []
    for case in data["cases"]:
        if a.only and case["name"] not in a.only.split(";"):
            continue
        t0 = time.time()
        pr, s, c = solve(data["design"], case, speeds, cares, a.wide, a.steps, a.report, [int(v) for v in a.knots.split(",")], a.sharp)
        acc = pr.acc.norm(dim=-1)
        w = (s["dt"][:, 1:] + s["dt"][:, :-1]) / 2
        w = w / w.sum(-1, keepdim=True)
        rms = (acc.square() * w).sum(-1).sqrt()
        calm = ((acc < 0.1) * w).sum(-1)
        # What the planner allows, or a few millimetres into the room kept.
        most = {"limits": 4, "speeds": 9, "edges": 9, "apart": 6, "width": 9}
        broken = torch.stack([(pr.miss.amax(-1) / 0.01), pr.slip.flatten(1).amax(-1) / 0.015] + [c[k].amax(-1) / m for k, m in most.items()], -1).amax(-1)
        for i, v in enumerate(speeds):
            mine = range(i * len(cares), (i + 1) * len(cares))
            fine = [j for j in mine if broken[j] <= 1]
            best = min(fine, key=lambda j: rms[j].item()) if fine else min(mine, key=lambda j: broken[j].item())
            side = s["p"][best, :, 1]
            row = dict(name=case["name"], speed=v, ok=bool(fine), broken=broken[best].item(), care=cares[best - mine[0]], turning=pr.bend(s["yaw"][..., None], s["dt"])[best].square().mean().sqrt().item(), wide=a.wide, rms=rms[best].item(), peak=acc[best].max().item(), calm=calm[best].item(),
                       across=(side.max() - side.min()).item(), off=pr.miss[best].max().item(), slip=pr.slip[best].max().item(),
                       worst={k: c[k][best].max().item() for k in ("balance", "limits", "speeds", "slip", "edges", "apart", "width")},
                       spread=(s["end"][best, ..., 1].max() - s["end"][best, ..., 1].min()).item())
            row["missed"] = [(round((k + 1) / pr.n, 3), round(1000 * m, 1)) for k, m in enumerate(pr.miss[best].tolist()) if m > 0.006]
            row["motion"] = dict(time=torch.cat([torch.zeros(1, device=dev), s["dt"][best].cumsum(0)]).tolist(), hub=s["p"][best].tolist(), yaw=s["yaw"][best].tolist(),
                                 arms=s["q"][best].tolist(), steer=s["steer"][best].tolist(), z=s["z"][best].tolist(), planted=case["planted"])
            results.append(row)
            print(f"{case['name']:28} {v:.2f} m/s {'ok ' if fine else 'NO '} care {row['care']} hub {row['rms']:.3f} rms {row['peak']:.2f} peak m/s2, calm {100 * row['calm']:.0f}%, across {1000 * row['across']:.0f} mm | off {1000 * row['off']:.0f} mm, slip {1000 * row['slip']:.0f} mm/s, worst "
                  + " ".join(f"{k} {x:.1f}" for k, x in row["worst"].items()) + f" | {time.time() - t0:.0f} s", flush=True)
    json.dump(results, open(a.out, "w"))


main()
