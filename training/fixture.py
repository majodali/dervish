"""Writes what the follower sees at a few moments, for tests/learned.test.ts to check that src/core/learned.ts sees the same.

  training/.venv/bin/python training/fixture.py
"""
import json
from pathlib import Path

import torch

from dervish.follower import LOOK, Follower
from dervish.robot import MODELS

OUT = Path(__file__).resolve().parent.parent / "tests" / "fixtures" / "follower.json"

if __name__ == "__main__":
    file = json.loads((MODELS / "basics-test.json").read_text())
    ids = [next(i for i, l in enumerate(file["lanes"]) if l["stage"] == s) for s in ("roll", "turn", "roll and lift", "step up")]
    turning = next(i for i, l in enumerate(file["lanes"]) if l["stage"] == "turn" and abs(l["exit"]["bending"]) > 0.1)
    cases = [(i, False) for i in ids] + [(ids[0], True), (turning, True)]
    cases += [(next(i for i, l in enumerate(file["lanes"]) if l["stage"] == s), False) for s in ("up stairs", "down stairs")]
    seen = []
    for turn, (i, late) in enumerate(cases):
        env = Follower(num_envs=1, seed=3 + turn, from_start=1.0, course="basics-test", reference="basics-test.json", lanes=[i],
                       sensing=(0.0, 0.0), delay=(0, 0), shove=0.3, stiff=(1.0, 1.0), play=(0.0, 0.0))
        torch.manual_seed(turn)
        for _ in range(40 + 25 * (turn % 4)):
            obs, _, done, _ = env.step(0.3 * torch.randn(1, 18, device=env.device))
            assert not done.any()
        lane = file["lanes"][i]
        if late:
            # As if near the end of the exercise, where the plan it sees runs on past its last frame.
            env.start += int(env.end_of[env.frame[0]] - env.frame[0]) - 70
            obs = env._observe(env._truth())
        k, last = int(env.frame[0] - env.offset[env.lane[0]]), len(lane["frames"]) - 1
        t = env._truth()
        r, p = t["reading"][0].tolist(), t["p"][0].tolist()
        joints = t["joints"][0].reshape(3, 5)[:, :4].tolist()
        # Places are given in the exercise's own axes, as it is driven in Rapier.
        ax, ay = lane["at"]
        need = sorted({min(last, a + b) for a in (k, *(k + x for x in LOOK), lane["exit"]["frame"]) for b in (-1, 0, 1)} | {last - 1, last})
        frames = {n: {**lane["frames"][n], "p": [lane["frames"][n]["p"][0] - ax, lane["frames"][n]["p"][1] - ay, lane["frames"][n]["p"][2]]} for n in need}
        seen.append({"stage": lane["stage"] + (", near the end" if late else ""), "rate": lane["rate"], "count": last + 1, "frame": k, "frames": frames, "exit": lane["exit"], "boxes": lane["boxes"], **({"stairs": lane["stairs"]} if "stairs" in lane else {}), "groundStep": file["heights"]["step"],
                     "body": {"p": [p[0] - ax, p[1] - ay, p[2]], "yaw": r[2], "pitch": r[0], "roll": r[1]}, "joints": joints,
                     "tipping": r[3:5], "effort": env.force[0, env.act].reshape(3, 5)[:, :2].tolist(), "velocity": r[5:8], "obs": obs["policy"][0].tolist()})
    OUT.write_text(json.dumps(seen))
    print("wrote", OUT, OUT.stat().st_size)
