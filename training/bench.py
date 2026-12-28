"""How many robots on stairs MuJoCo Warp steps at once on the GPU, and how fast, holding still under the motor law.

  training/.venv/bin/python training/bench.py [worlds ...]
"""
import sys
import time

import mujoco
import mujoco_warp as mjw
import numpy as np
import torch
import warp as wp

from dervish.robot import Robot, load

model, meta = load("up-the-stairs")
robot = Robot(model, meta)
data = mujoco.MjData(model)
mujoco.mj_forward(model, data)
qadr = torch.tensor(robot.qadr.reshape(-1), device="cuda")
vadr = torch.tensor(robot.vadr.reshape(-1), device="cuda")
act = torch.tensor(robot.act.reshape(-1), device="cuda")
kp = torch.tensor(np.tile(robot.on_position, meta["legs"]), device="cuda", dtype=torch.float32)
kd = torch.tensor(np.tile(robot.on_speed, meta["legs"]), device="cuda", dtype=torch.float32)
most = torch.tensor(np.tile(robot.strength, meta["legs"]), device="cuda", dtype=torch.float32)

for n in [int(x) for x in sys.argv[1:]] or [256, 1024, 4096, 8192]:
    m = mjw.put_model(model)
    d = mjw.put_data(model, data, nworld=n, nconmax=16, njmax=96, naconmax=n * 12)
    qpos, qvel, ctrl = (wp.to_torch(a) for a in (d.qpos, d.qvel, d.ctrl))
    target = qpos[:, qadr].clone()

    def step():
        ctrl[:, act] = torch.clamp(kp * (target - qpos[:, qadr]) - kd * qvel[:, vadr], -most, most)
        mjw.step(m, d)

    for _ in range(3):
        step()
    wp.synchronize()
    with wp.ScopedCapture() as capture:
        mjw.step(m, d)
    graph = capture.graph
    steps = 960
    wp.synchronize()
    t = time.perf_counter()
    for _ in range(steps):
        ctrl[:, act] = torch.clamp(kp * (target - qpos[:, qadr]) - kd * qvel[:, vadr], -most, most)
        wp.capture_launch(graph)
    wp.synchronize()
    took = time.perf_counter() - t
    z = wp.to_torch(d.xpos)[:, robot.hub, 2]
    ncon = wp.to_torch(d.nacon).item() if hasattr(d, "nacon") else -1
    print(f"{n:6d} robots: {steps * n / took / 1e3:8.0f} k steps/s = {steps * n / took / 960:7.0f} simulated s per s; hub z {z.mean().item()*1000:.1f} mm (min {z.min().item()*1000:.1f}); contacts {ncon}")
