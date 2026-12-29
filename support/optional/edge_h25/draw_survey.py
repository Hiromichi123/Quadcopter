"""Host-only 2025 printed-sheet fixtures. Do not ship draws or seeds to the planner."""

import argparse
import hashlib
import json
import random
import sys
from pathlib import Path

BLOCKED = ("A3B3", "A4B3", "A5B3")


def layout(seed):
    """Two same-cell pairs and two targets on opposite sides of a shared line."""
    if type(seed) is not int or not 0 <= seed < 2**32:
        raise ValueError("expected a 32-bit seed")
    rng = random.Random(seed)
    free = [
        (a, b)
        for a in range(1, 10)
        for b in range(1, 8)
        if f"A{a}B{b}" not in (*BLOCKED, "A9B1")
    ]
    left = rng.choice([(x, y) for x, y in free if (x + 1, y) in free])
    right = (left[0] + 1, left[1])
    others = rng.sample([p for p in free if p not in (left, right)], 6)
    animals = []

    def add(name, cell, dx, dy):
        animals.append(
            (name, 500 * cell[0] + dx, 500 * cell[1] + dy, rng.randrange(-180, 180))
        )

    dy = rng.randint(-75, 75)
    add("tiger", left, 138, dy)
    add("tiger", right, -138, dy + rng.randint(-35, 35))
    for cell, pair in zip(others[:2], [("wolf", "wolf"), ("monkey", "peacock")]):
        rng_flip = rng.choice([-1, 1])
        for sign, name in zip((-1, 1), pair):
            add(
                name,
                cell,
                sign * rng.randint(112, 135),
                sign * rng_flip * rng.randint(10, 95),
            )
    for cell, name in zip(others[2:], ["elephant", "elephant", "monkey", "peacock"]):
        radius = 28 if name == "elephant" else 136
        add(name, cell, rng.randint(-radius, radius), rng.randint(-radius, radius))
    return animals


def build(attachment, folder, seed):
    sys.path.insert(
        0, str(Path(__file__).resolve().parents[1] / "jxg_web_server/simulation")
    )
    from nuedc.prints import habitat

    animals = layout(seed)
    folder.mkdir(parents=True, exist_ok=False)
    texture = folder / "habitat.png"
    habitat(attachment, animals=animals, output=texture)
    truth = dict(
        version=1,
        seed=seed,
        blocked=list(BLOCKED),
        texture_sha256=hashlib.sha256(texture.read_bytes()).hexdigest(),
        animals=[
            dict(species=k, x_mm=x, y_mm=y, clockwise_deg=r) for k, x, y, r in animals
        ],
    )
    (folder / "draw.json").write_text(json.dumps(truth, indent=2) + "\n")


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("attachment", type=Path)
    p.add_argument("folder", type=Path)
    p.add_argument("--seed", type=int, required=True)
    a = p.parse_args()
    build(a.attachment, a.folder, a.seed)
