"""Gives a checkpoint's actor and critic one more input, weighted zero at first so the policy acts as before, for carrying on
training after an observation is added. The optimizer's state is dropped; training starts it afresh.

  training/.venv/bin/python training/widen.py runs/yard/<run>/final.pt widened.pt [spread]

The new input goes at the end of the actor's observation, which is also where it falls in the critic's (the actor's
observation comes first there). `spread`: what the normaliser takes as the new input's typical size (default 0.05).
"""
import sys

import torch


def widen(state, at, spread):
    w = state["mlp.0.weight"]
    state["mlp.0.weight"] = torch.cat([w[:, :at], torch.zeros(w.shape[0], 1, dtype=w.dtype), w[:, at:]], 1)
    for name, value in (("_mean", 0.0), ("_var", spread ** 2), ("_std", spread)):
        b = state[f"obs_normalizer.{name}"]
        state[f"obs_normalizer.{name}"] = torch.cat([b[:, :at], torch.full((1, 1), value, dtype=b.dtype), b[:, at:]], 1)


def main(src, out, spread="0.05"):
    d = torch.load(src, weights_only=False, map_location="cpu")
    at = d["actor_state_dict"]["mlp.0.weight"].shape[1]
    widen(d["actor_state_dict"], at, float(spread))
    widen(d["critic_state_dict"], at, float(spread))
    d.pop("optimizer_state_dict", None)
    torch.save(d, out)
    print(f"wrote {out}: actor {at} -> {at + 1} inputs")


if __name__ == "__main__":
    main(*sys.argv[1:4])
