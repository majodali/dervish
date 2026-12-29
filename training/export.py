"""Writes a checkpoint's actor as a policy file, as training does at the end: for trying a run that is still going.

  training/.venv/bin/python training/export.py runs/pirouette/<run>/model_500.pt policies/pirouette.json
"""
import sys
from pathlib import Path

import torch

from balance import CONFIG, export


def main(checkpoint, out):
    from rsl_rl.models import MLPModel
    state = torch.load(checkpoint, map_location="cpu", weights_only=False)["actor_state_dict"]
    inputs = state["mlp.0.weight"].shape[1]
    outputs = state["mlp.4.weight"].shape[0]
    from tensordict import TensorDict
    obs = TensorDict({"policy": torch.zeros(1, inputs)}, batch_size=[1])
    cfg = dict(CONFIG["actor"])
    cfg.pop("class_name")
    actor = MLPModel(obs, {"actor": ["policy"]}, "actor", outputs, **cfg)
    actor.load_state_dict(state)
    export(actor, Path(out), note=f"Exported from {Path(checkpoint).name} by training/export.py.")
    print("wrote", out)


if __name__ == "__main__":
    main(*sys.argv[1:3])
