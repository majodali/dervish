"""Trains a driver to balance on two wheels on a bare floor (dervish/balance.py), with PPO from rsl-rl.

  training/.venv/bin/python training/balance.py train [--iterations 1500] [--envs 4096] [--start run.pt] [--rigid]
  training/.venv/bin/python training/balance.py test [policies/balance.json] [--rigid]

The arms and shin give unless --rigid. --start begins from another run's actor alone (its critic may see other things);
--resume carries on with everything.

Training logs and checkpoints go to training/runs/ (not kept in git). The policy is written to training/policies/balance.json,
small enough to run in the browser: an MLP's weights and the observation scaling.
"""
import argparse
import json
import time
from pathlib import Path

import torch

from dervish.balance import HUB_SCALE, LIFTED_ARMS, SCALE, Balance

HERE = Path(__file__).resolve().parent

CONFIG = {
    "num_steps_per_env": 24,
    "save_interval": 250,
    "obs_groups": {"actor": ["policy"], "critic": ["critic"]},
    "logger": "tensorboard",
    "multi_gpu": None,
    "algorithm": {
        "class_name": "PPO", "num_learning_epochs": 5, "num_mini_batches": 4, "clip_param": 0.2, "gamma": 0.99, "lam": 0.95,
        "value_loss_coef": 1.0, "entropy_coef": 0.005, "learning_rate": 1e-3, "max_grad_norm": 1.0, "schedule": "adaptive",
        "desired_kl": 0.01,
    },
    "actor": {
        "class_name": "MLPModel", "hidden_dims": [128, 128], "activation": "elu", "obs_normalization": True,
        "distribution_cfg": {"class_name": "GaussianDistribution", "init_std": 0.5},
    },
    "critic": {"class_name": "MLPModel", "hidden_dims": [256, 256], "activation": "elu", "obs_normalization": True},
}


def export(actor, path: Path, note="Made by training/balance.py; observation and actions as in training/dervish/balance.py."):
    """The actor as plain numbers: normalise the observation, then layers with ELU between them."""
    norm = actor.obs_normalizer
    r = lambda t: [float(f"{v:.6g}") for v in t] if isinstance(t[0], float) else [r(x) for x in t]
    layers = [m for m in actor.mlp if isinstance(m, torch.nn.Linear)]
    out = {
        "note": note,
        "mean": r(norm.mean.tolist()), "std": r((norm.std + norm.eps).tolist()),
        "layers": [{"w": r(l.weight.tolist()), "b": r(l.bias.tolist())} for l in layers],
        "activation": "elu", "scale": SCALE.tolist(), "hubScale": HUB_SCALE.tolist(), "liftedArms": LIFTED_ARMS, "rate": 120,
    }
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(out))


def load_policy(path: Path, device="cuda"):
    p = json.loads(path.read_text())
    mean, std = (torch.tensor(p[k], device=device) for k in ("mean", "std"))
    layers = [(torch.tensor(l["w"], device=device), torch.tensor(l["b"], device=device)) for l in p["layers"]]

    def act(x):
        x = (x - mean) / std
        for i, (w, b) in enumerate(layers):
            x = x @ w.T + b
            if i < len(layers) - 1:
                x = torch.nn.functional.elu(x)
        return x
    return act


def test(act, envs=2048, seed=12345, label="", **kw):
    """Each robot's first 10 s: how many stay up. Realistic sensing, a control step late, contacts varied, shoves up to 0.15 m/s."""
    env = Balance(num_envs=envs, seed=seed, **kw)
    first = torch.zeros(envs, dtype=torch.bool, device="cuda")
    fell = torch.zeros(envs, dtype=torch.bool, device="cuda")
    away = torch.zeros(envs, device="cuda")
    arms = torch.tensor([5 * k + i for k in range(3) for i in (0, 1)], device="cuda")
    straining, steps, rms = 0.0, 0, 0.0
    obs = env.get_observations()
    with torch.inference_mode():
        for _ in range(env.max_episode_length):
            p = env.qpos[:, 0:2] - env.home
            away = torch.where(first, away, torch.maximum(away, p.norm(dim=-1)))
            obs, _, done, extras = env.step(act(obs["policy"]))
            share = (env.force[:, env.act[arms]] / (env.strength[arms] * env.strong[:, None])).abs()
            straining += (share >= 0.95).any(-1).float().mean().item()
            rms += (share ** 2).mean().item()
            steps += 1
            fallen = done & ~extras["time_outs"]
            fell |= fallen & ~first
            first |= done
    up = (~fell).float().mean().item()
    print(f"{label}stayed up {up * 100:.1f}% of {envs}; furthest from home: median {away.median().item() * 1000:.0f} mm, worst {away.max().item() * 1000:.0f} mm; "
          f"arms at 95% of strength {straining / steps * 100:.0f}% of the time, rms {(rms / steps) ** 0.5:.2f} of it")
    return up


def train(iterations, envs, resume=None, start=None, flex=True):
    from rsl_rl.runners import OnPolicyRunner
    env = Balance(num_envs=envs, seed=int(time.time()) % 100000, flex=flex)
    log = HERE / "runs" / "balance" / time.strftime("%Y-%m-%d_%H-%M-%S")
    runner = OnPolicyRunner(env, CONFIG, str(log), device="cuda")
    if resume:
        runner.load(resume)
    elif start:
        runner.load(start, load_cfg={"actor": True})
    runner.learn(iterations, init_at_random_ep_len=True)
    runner.save(str(log / "final.pt"))
    actor = runner.alg.get_policy()
    export(actor, HERE / "policies" / "balance.json")
    print("wrote", HERE / "policies" / "balance.json")


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("what", choices=["train", "test"])
    ap.add_argument("policy", nargs="?", default=str(HERE / "policies" / "balance.json"))
    ap.add_argument("--iterations", type=int, default=1500)
    ap.add_argument("--envs", type=int, default=4096)
    ap.add_argument("--resume")
    ap.add_argument("--start")
    ap.add_argument("--rigid", action="store_true")
    ap.add_argument("--sweep", action="store_true", help="also try stiffer and softer parts, and more play")
    a = ap.parse_args()
    flex = not a.rigid
    if a.what == "train":
        train(a.iterations, a.envs, a.resume, a.start, flex)
    else:
        act = load_policy(Path(a.policy))
        drafted = dict(stiff=(1.0, 1.0), play=(0.0, 0.0)) if flex else {}
        test(act, label="realistic sensing: ", sensing=(1.0, 1.0), delay=(1, 1), flex=flex, **drafted)
        test(act, label="perfect sensing:   ", sensing=(0.0, 0.0), delay=(0, 0), flex=flex, **drafted)
        test(act, label="no shoves:         ", sensing=(1.0, 1.0), delay=(1, 1), shove=0.0, flex=flex, **drafted)
        if flex and a.sweep:
            import math
            for s in (2.0, 0.5, 0.35, 0.25, 0.15):
                test(act, envs=1024, label=f"stiffness x{s:<5}:   ", sensing=(1.0, 1.0), delay=(1, 1), stiff=(s, s), play=(0.0, 0.0))
            for p in (0.1, 0.25, 0.5, 1.0):
                r = math.radians(p)
                test(act, envs=1024, label=f"play {p:<4} deg:     ", sensing=(1.0, 1.0), delay=(1, 1), stiff=(1.0, 1.0), play=(r, r))
