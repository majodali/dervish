"""Trains a driver on the basic exercises (dervish/follower.py), a stage at a time, and measures how steady it is.

  training/.venv/bin/python training/basics.py train --upto lift [--iterations 2000] [--resume run.pt]
  training/.venv/bin/python training/basics.py test policy.json [--upto lift] [--seen]

--upto: the stages up to and including this one, earlier ones staying in the mix so that they aren't forgotten; the newest is
drawn twice as often. Tests use exercises never trained on (basics-test), unless --seen. Writes training/policies/basics.json.
"""
import argparse
import copy
import json
import time
from pathlib import Path

import torch

from balance import CONFIG, export, load_policy
from dervish.balance import HUB_SCALE
from dervish.follower import Follower
from dervish.robot import MODELS

HERE = Path(__file__).resolve().parent
# Frames after its exit for which an exercise is still scored; it carries on for 300. With 60, a driver that bolted near the end
# of its plan passed everything.
CARRIED = 290
POLICY = HERE / "policies" / "basics.json"


def config():
    c = copy.deepcopy(CONFIG)
    # A horizon of about 3 s, as long as a lift takes; it was 0.8 s. Exploration is as CONFIG has it: with less (entropy 0.001,
    # smaller steps) it narrowed before the driver had found out how to balance on two wheels, and it never did.
    c["algorithm"].update(gamma=0.997)
    c["actor"]["hidden_dims"], c["critic"]["hidden_dims"] = [256, 256, 128], [512, 256, 128]
    c["actor"]["distribution_cfg"].update(init_std=0.5, std_range=(0.03, 1.0))
    return c


def lanes_upto(name, stage, more=""):
    ref = json.loads((MODELS / f"{name}.json").read_text())
    use = ref["stages"][:ref["stages"].index(stage) + 1]
    stages = [x["stage"] for x in ref["lanes"]]
    count = {s: stages.count(s) for s in use}
    lanes = [i for i, s in enumerate(stages) if s in use]
    share = {s: 0.3 if s == "stand" else 2.0 if s == use[-1] else 1.0 for s in use}
    for part in filter(None, more.split(",")):
        s, by = part.split(":")
        share[s] = float(by)
    return lanes, [share[stages[i]] / count[stages[i]] for i in lanes], [stages[i] for i in lanes], use


def save(actor, path):
    export(actor, path, note="Made by training/basics.py; observation and actions as in training/dervish/follower.py.")
    p = json.loads(path.read_text())
    p.update(scale=Follower.scales.tolist(), hubScale=HUB_SCALE.tolist(), liftedArms=Follower.lifted_arms, sees="ahead")
    path.write_text(json.dumps(p))


def train(a):
    from rsl_rl.runners import OnPolicyRunner
    lanes, weights, _, use = lanes_upto("basics", a.upto, a.share)
    if a.crowding is not None:
        Follower.crowding = a.crowding
    env = Follower(num_envs=a.envs, seed=int(time.time()) % 100000, course="basics", reference="basics.json", lanes=lanes, weights=weights, focus=a.focus, aloft=a.aloft, from_start=0.2)
    log = HERE / "runs" / "basics" / (time.strftime("%Y-%m-%d_%H-%M-%S") + "-" + a.upto.replace(" ", "-"))
    runner = OnPolicyRunner(env, config(), str(log), device="cuda")
    if a.resume:
        # A widened checkpoint (widen.py) has no optimiser state.
        fresh = "optimizer_state_dict" not in torch.load(a.resume, map_location="cpu", weights_only=False)
        runner.load(a.resume, load_cfg={"actor": True, "critic": True, "optimizer": not fresh, "iteration": True})
    if a.explore:
        # Exploration narrows as exercises are mastered; new ones need it wide again.
        with torch.no_grad():
            runner.alg.actor.distribution.std_param.clamp_(min=a.explore)
    print("training", use, "in", log, flush=True)
    runner.learn(a.iterations, init_at_random_ep_len=False)
    runner.save(str(log / "final.pt"))
    save(runner.alg.get_policy(), Path(a.out) if a.out else POLICY)


def test(a):
    act = load_policy(Path(a.policy))
    name = "basics" if a.seen else "basics-test"
    lanes, weights, stages, use = lanes_upto(name, a.upto)
    n = a.envs
    for label, kw in (("realistic sensing, shoves", dict(sensing=(1.0, 1.0), delay=(1, 1))), ("perfect sensing, no shoves", dict(sensing=(0.0, 0.0), delay=(0, 0), shove=0.0))):
        env = Follower(num_envs=n, seed=5, from_start=1.0, course=name, reference=f"{name}.json", lanes=lanes, weights=weights, stiff=(1.0, 1.0), play=(0.0, 0.0), **kw)
        lane = env.lane.clone()
        z = lambda: torch.zeros(n, device="cuda")
        live, fell, count, straining, over, leave, leaving, worst = torch.ones(n, dtype=torch.bool, device="cuda"), z(), z(), z(), z(), z(), z(), z()
        sums = {k: z() for k in ("shaking", "tipping", "pace")}
        why = {}
        arms = env.act[torch.tensor([5 * j + i for j in range(3) for i in (0, 1)], device="cuda")]
        strength = env.strength[torch.tensor([5 * j + i for j in range(3) for i in (0, 1)], device="cuda")]
        until = env.exit_at[lane] - env.offset[lane]
        obs = env.get_observations()
        with torch.inference_mode():
            for i in range(int((until + CARRIED).max())):
                raw = act(obs["policy"])
                obs, _, done, extras = env.step(raw)
                now = live & (i <= until + CARRIED)               # and on after leaving, nearly to the end
                bad = now & done.bool() & ~extras["time_outs"].bool()
                for k, v in env.why.items():
                    for s in set(stages):
                        c = int((v & bad & torch.tensor([stages[j] == s for j in range(len(lanes))], device="cuda")[lane]).sum())
                        if c:
                            why[(s, k)] = why.get((s, k), 0) + c
                fell += bad.float()
                live &= ~done.bool()
                on = (now & ~done.bool()).float()
                count += on
                for k in sums:
                    sums[k] += env.steady[k] * on
                straining += ((env.force[:, arms] / (strength * env.strong[:, None])).abs() >= 0.95).any(-1).float() * on
                over += (raw.abs() >= 3).float().mean(-1) * on
                away = (env.qpos[:, :2] - env.ref_p[env.frame, :2]).norm(dim=-1)
                worst = torch.where(on.bool(), torch.maximum(worst, away), worst)
                near = on * ((i - until).abs() <= 15).float()
                leave += (env.qvel[:, :2] - env.exit_v[lane]).norm(dim=-1) * near
                leaving += near
        print(f"{label}: got through {100 * (1 - fell.mean()):.1f}% of {n}")
        for s in use:
            mine = torch.tensor([stages[j] == s for j in range(len(lanes))], device="cuda")[lane]
            c = count[mine].sum().clamp(min=1)
            rms = {k: (v[mine].sum() / c).sqrt().item() for k, v in sums.items()}
            print(f"  {s:<14}{100 * (1 - fell[mine].mean()):5.1f}% of {int(mine.sum()):<4} shaking {rms['shaking']:.2f} m/s2, rocking {rms['tipping'] * 57.3:.1f} deg/s, speed off by {rms['pace'] * 1000:.0f} mm/s, "
                  f"leaving {1000 * leave[mine].sum() / leaving[mine].sum().clamp(min=1):.0f} mm/s off, at most {1000 * worst[mine].median():.0f} mm away, arms strained {100 * straining[mine].sum() / c:.1f}%, at limit {100 * over[mine].sum() / c:.1f}%"
                  + ("; " + ", ".join(f"{k} {v}" for (t, k), v in why.items() if t == s) if fell[mine].any() else ""))


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("what", choices=["train", "test"])
    p.add_argument("policy", nargs="?", default=str(POLICY))
    p.add_argument("--upto", default="step down")
    p.add_argument("--iterations", type=int, default=2000)
    p.add_argument("--envs", type=int, default=None)
    p.add_argument("--resume")
    p.add_argument("--focus", type=float, default=0.0)
    p.add_argument("--aloft", type=float, default=0.5, help="share of starts partway that have a wheel up, or nearly")
    p.add_argument("--share", default="", help="how often to draw stages, others being 1 and the newest 2, as in pirouette:4,stand:0.3")
    p.add_argument("--crowding", type=float, help="cost of a wheel off its place where there is little room")
    p.add_argument("--out")
    p.add_argument("--explore", type=float, help="after --resume, widen exploration to at least this")
    p.add_argument("--seen", action="store_true")
    a = p.parse_args()
    a.envs = a.envs or (4096 if a.what == "train" else 1024)
    (train if a.what == "train" else test)(a)
