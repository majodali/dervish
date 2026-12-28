"""The shoved drives of research/shoves.ts, up and down, driven in MuJoCo by the rule-based driver.

  SEED=101 training/.venv/bin/python training/shoves.py [count]

Same random shoves as shoves.ts for the same SEED. Prints the same first line: how many of 2 x count arrive.
"""
import os
import sys
from multiprocessing import Pool

from drive import drive


def mulberry32(seed: int):
    a = seed & 0xFFFFFFFF

    def imul(x, y):
        return (x * y) & 0xFFFFFFFF

    def rnd():
        nonlocal a
        a = (a + 0x6D2B79F5) & 0xFFFFFFFF
        t = imul(a ^ (a >> 15), 1 | a)
        t = ((t + imul(t ^ (t >> 7), 61 | t)) & 0xFFFFFFFF) ^ t
        return ((t ^ (t >> 14)) & 0xFFFFFFFF) / 4294967296

    return rnd


def one(job):
    course, shove = job
    return drive(course, shove, quiet=True)[0] == "ARRIVED"


if __name__ == "__main__":
    import math
    count = int(sys.argv[1]) if len(sys.argv) > 1 else int(os.environ.get("COUNT", 15))
    random = mulberry32(int(os.environ.get("SEED", 7)))
    jobs = []
    for i in range(count):
        at, angle, size, turn = 0.9 + 2.8 * random(), 2 * math.pi * random(), 0.05 + 0.1 * random(), 0.4 * (random() - 0.5)
        for course in ("Up the stairs", "Down the stairs"):
            jobs.append((course, [at, angle, size, turn]))
    with Pool(int(os.environ.get("POOL", 15))) as pool:
        ok = pool.map(one, jobs)
    up, down = sum(ok[0::2]), sum(ok[1::2])
    print(f"mujoco: {up + down} of {len(ok)} (up {up}, down {down}) {''.join('1' if x else '0' for x in ok)}")
