"""Where and why robots fall in one lane of the yard: python why_fell.py <lane> [policy] [yard name: yard or yard-test]"""
import sys
from pathlib import Path
import torch
from balance import load_policy
from dervish.pirouette import Pirouette, RATE

lane = int(sys.argv[1])
YARD_NAME = sys.argv[3] if len(sys.argv) > 3 else "yard"
act = load_policy(Path(sys.argv[2] if len(sys.argv) > 2 else Path(__file__).parent / "policies" / "yard.json"))
for label, kw in (("realistic", dict(sensing=(1.0, 1.0), delay=(1, 1))), ("perfect", dict(sensing=(0.0, 0.0), delay=(0, 0)))):
    env = Pirouette(num_envs=512, seed=5, from_start=1.0, course=YARD_NAME, reference=f"{YARD_NAME}.json", lanes=[lane], stiff=(1.0, 1.0), play=(0.0, 0.0), **kw)
    done_once = torch.zeros(512, dtype=torch.bool, device="cuda")
    reasons, when = {}, []
    obs = env.get_observations()
    with torch.inference_mode():
        for i in range(env.max_episode_length):
            obs, _, done, ex = env.step(act(obs["policy"]))
            fell = done & ~ex["time_outs"] & ~done_once
            for k, v in env.why.items():
                reasons[k] = reasons.get(k, 0) + int((v & fell).sum())
            when += [i / RATE] * int(fell.sum())
            done_once |= done
    w = torch.tensor(when) if when else torch.zeros(1)
    print(f"{label}: {len(when)} of 512 fell; seconds into the reference: median {w.median().item():.2f}, from {w.min().item():.2f} to {w.max().item():.2f}; " + ", ".join(f"{k} {v}" for k, v in reasons.items() if v))
