"""Trains a driver to follow the plan (dervish/pirouette.py), with PPO from rsl-rl: the pirouette on the floor, or with
--yard every lane of the training yard (src/core/yard.ts) at once: the floor pirouette and stepping through obstacles.

  training/.venv/bin/python training/pirouette.py train [--yard [--weights 1,1,...]] [--iterations 3000] [--envs 4096] [--resume run.pt] [--rigid]
  training/.venv/bin/python training/pirouette.py test [--yard] [policy.json] [--sweep] [--rigid] [--lanes 0,2]

Writes training/policies/pirouette.json, or with --yard general.json (yard.json with --blind, for the step 7 driver), in the same form as balance.json (see balance.py's export()).
"""
import argparse
import copy
import math
import time
from pathlib import Path

import torch

from balance import CONFIG, export, load_policy
from dervish.pirouette import Pirouette

HERE = Path(__file__).resolve().parent
POLICY = HERE / "policies" / "pirouette.json"
YARD = dict(course="yard", reference="yard.json")


def test(act, envs=2048, seed=12345, label="", **kw):
    """Every robot from the start of its plan to the end: how many get there, how close to the plan, how hard the arms work.
    With several lanes, how many got through in each too."""
    env = Pirouette(num_envs=envs, seed=seed, from_start=1.0, **kw)
    lane = env.lane.clone()
    done_once = torch.zeros(envs, dtype=torch.bool, device="cuda")
    fell = torch.zeros(envs, dtype=torch.bool, device="cuda")
    worst = torch.zeros(envs, device="cuda")
    arms = torch.tensor([5 * k + i for k in range(3) for i in (0, 1)], device="cuda")
    straining, steps, rms = 0.0, 0, 0.0
    obs = env.get_observations()
    with torch.inference_mode():
        for _ in range(env.max_episode_length):
            obs, _, done, extras = env.step(act(obs["policy"]))
            k = env.frame
            away = (env.qpos[:, 0:2] - env.ref_p[k, :2]).norm(dim=-1)
            worst = torch.where(done_once, worst, torch.maximum(worst, away))
            share = (env.force[:, env.act[arms]] / (env.strength[arms] * env.strong[:, None])).abs()
            live = ~done_once
            if live.any():
                straining += (share[live] >= 0.95).any(-1).float().mean().item()
                rms += (share[live] ** 2).mean().item()
                steps += 1
            fallen = done & ~extras["time_outs"]
            fell |= fallen & ~done_once
            done_once |= done
    ok = (~fell).float().mean().item()
    print(f"{label}got through {ok * 100:.1f}% of {envs}; furthest from the plan's hub: median {worst.median().item() * 1000:.0f} mm, "
          f"worst {worst.max().item() * 1000:.0f} mm; arms at 95% of strength {straining / max(steps, 1) * 100:.1f}% of the time, rms {(rms / max(steps, 1)) ** 0.5:.2f} of it")
    if len(env.lane_names) > 1:
        for i, name in enumerate(env.lane_names):
            mine = lane == i
            print(f"    {name:<28} {(~fell[mine]).float().mean().item() * 100:5.1f}% of {int(mine.sum())}, worst {worst[mine].max().item() * 1000:.0f} mm")
    return ok


# A larger network for the yard's many courses: the actor and critic's hidden layers.
WIDE = {"actor": [256, 256, 128], "critic": [512, 256, 128]}


def train(iterations, envs, resume=None, flex=True, where=None, policy=POLICY, wide=False, kl=None):
    from rsl_rl.runners import OnPolicyRunner
    env = Pirouette(num_envs=envs, seed=int(time.time()) % 100000, flex=flex, **(where or {}))
    log = HERE / "runs" / ("yard" if where else "pirouette") / time.strftime("%Y-%m-%d_%H-%M-%S")
    cfg = copy.deepcopy(CONFIG)
    if wide:
        cfg["actor"]["hidden_dims"], cfg["critic"]["hidden_dims"] = WIDE["actor"], WIDE["critic"]
    if kl:
        cfg["algorithm"]["desired_kl"] = kl
    runner = OnPolicyRunner(env, cfg, str(log), device="cuda")
    if resume:
        # A checkpoint widened by widen.py has no optimizer state: start that afresh.
        has_optimizer = "optimizer_state_dict" in torch.load(resume, weights_only=False, map_location="cpu")
        runner.load(resume, load_cfg=None if has_optimizer else {"actor": True, "critic": True, "iteration": True})
    # Each robot already starts at its own moment of the plan.
    runner.learn(iterations, init_at_random_ep_len=False)
    runner.save(str(log / "final.pt"))
    export(runner.alg.get_policy(), policy, note="Made by training/pirouette.py; observation and actions as in training/dervish/pirouette.py.")
    print("wrote", policy)


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("what", choices=["train", "test"])
    ap.add_argument("policy", nargs="?")
    ap.add_argument("--yard", action="store_true")
    ap.add_argument("--yard-name", default="yard", help="which yard: yard (training) or yard-test (never trained on)")
    ap.add_argument("--lanes")
    ap.add_argument("--weights", help="how often each lane is chosen in training, comma-separated")
    ap.add_argument("--iterations", type=int, default=3000)
    ap.add_argument("--envs", type=int, default=4096)
    ap.add_argument("--resume")
    ap.add_argument("--rigid", action="store_true")
    ap.add_argument("--wide", action="store_true", help="the larger network (WIDE)")
    ap.add_argument("--kl", type=float, help="smaller steps for each update (PPO's desired KL, 0.01 by default)")
    ap.add_argument("--focus", type=float, default=0.0, help="in training, the share of runs starting partway that start shortly before where robots fall most")
    ap.add_argument("--blind", action="store_true", help="without the ground's height, for policies made before it")
    ap.add_argument("--sweep", action="store_true")
    a = ap.parse_args()
    flex = not a.rigid
    where = dict(course=a.yard_name, reference=f"{a.yard_name}.json") if a.yard else {}
    if a.blind:
        where["see_ground"] = False
    if a.lanes:
        where["lanes"] = [int(x) for x in a.lanes.split(",")]
    policy = Path(a.policy) if a.policy else HERE / "policies" / (("yard.json" if a.blind else "general.json") if a.yard else "pirouette.json")
    if a.what == "train":
        if a.weights:
            where["weights"] = [float(x) for x in a.weights.split(",")]
        if a.focus:
            where["focus"] = a.focus
        train(a.iterations, a.envs, a.resume, flex, where, policy, a.wide, a.kl)
    else:
        act = load_policy(policy)
        drafted = dict(stiff=(1.0, 1.0), play=(0.0, 0.0), **where) if flex else dict(where)
        test(act, label="realistic sensing: ", sensing=(1.0, 1.0), delay=(1, 1), flex=flex, **drafted)
        test(act, label="perfect sensing:   ", sensing=(0.0, 0.0), delay=(0, 0), flex=flex, **drafted)
        test(act, label="no shoves:         ", sensing=(1.0, 1.0), delay=(1, 1), shove=0.0, flex=flex, **drafted)
        if flex and a.sweep:
            for s in (2.0, 0.5, 0.35, 0.25):
                test(act, envs=1024, label=f"stiffness x{s:<5}:   ", sensing=(1.0, 1.0), delay=(1, 1), stiff=(s, s), play=(0.0, 0.0), **where)
            for p in (0.25, 0.5, 1.0):
                r = math.radians(p)
                test(act, envs=1024, label=f"play {p:<4} deg:     ", sensing=(1.0, 1.0), delay=(1, 1), stiff=(1.0, 1.0), play=(r, r), **where)
