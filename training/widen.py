"""Gives a checkpoint's actor and critic one more input (or several), weighted zero at first so the policy acts as before, for carrying on
training after an observation is added. The optimizer's state is dropped; training starts it afresh.

  training/.venv/bin/python training/widen.py runs/yard/<run>/final.pt widened.pt [spread] [at] [more]

The new input goes at the end of the actor's observation, which is also where it falls in the critic's (the actor's
observation comes first there). `spread`: what the normaliser takes as the new input's typical size (default 0.05).
`at`: put the new inputs there instead of at the end, `more`: how many. The wheel directions of basics.py were `1 161 6`.
"""
import sys

import torch


def widen(state, at, spread, more=1):
    w = state["mlp.0.weight"]
    state["mlp.0.weight"] = torch.cat([w[:, :at], torch.zeros(w.shape[0], more, dtype=w.dtype), w[:, at:]], 1)
    for name, value in (("_mean", 0.0), ("_var", spread ** 2), ("_std", spread)):
        b = state[f"obs_normalizer.{name}"]
        state[f"obs_normalizer.{name}"] = torch.cat([b[:, :at], torch.full((1, more), value, dtype=b.dtype), b[:, at:]], 1)


def main(src, out, spread="0.05", at=None, more="1"):
    d = torch.load(src, weights_only=False, map_location="cpu")
    inputs, more = d["actor_state_dict"]["mlp.0.weight"].shape[1], int(more)
    at = inputs if at is None else int(at)
    widen(d["actor_state_dict"], at, float(spread), more)
    widen(d["critic_state_dict"], at, float(spread), more)
    d.pop("optimizer_state_dict", None)
    torch.save(d, out)
    print(f"wrote {out}: actor {inputs} -> {inputs + more} inputs")


if __name__ == "__main__":
    main(*sys.argv[1:6])
