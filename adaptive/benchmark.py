"""Evaluate both policies at identical positions, recording all failures."""

import argparse
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

from src.evaluation import sample
from src.grasp_fsm import Task
from src.robot_model import save
from src.simulation import scene
from .task import AdaptiveTask


def pair(case):
    region, seed = case
    x, y = sample(seed, region)
    rows = []
    for label, policy in (("vertical", Task), ("adaptive", AdaptiveTask)):
        task = policy(scene(x, y))
        result = task.run()
        pitch = getattr(task, "adjustments", {})
        rows.append(dict(region=region, seed=seed, policy=label,
                         pregrasp_deg=pitch.get("pregrasp", ""),
                         approach_deg=pitch.get("approach", ""),
                         lift_deg=pitch.get("lift", ""), **result))
    return rows


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path, help="New directory for the paired CSV")
    parser.add_argument("--workers", type=int, default=3)
    args = parser.parse_args()
    if args.output.exists() or args.workers < 1:
        parser.error("Choose a new output path and a positive worker count.")
    cases = [(region, start + i) for region, start, size in
             [("edge", 410000, 100), ("base", 420000, 40)] for i in range(size)]
    with ProcessPoolExecutor(args.workers) as pool:
        pairs = list(pool.map(pair, cases, chunksize=4))
    args.output.mkdir(parents=True, exist_ok=False)
    rows = [row for group in pairs for row in group]
    save(args.output.resolve() / "pairs.csv", rows)
    for region in ("edge", "base"):
        for policy in ("vertical", "adaptive"):
            group = [r for r in rows if r["region"] == region and r["policy"] == policy]
            passed = sum(r["success"] for r in group)
            collisions = sum(r["unexpected_collision"] for r in group)
            drops = sum(r["drop"] for r in group)
            print(f"{region} {policy}: {passed}/{len(group)}, collisions={collisions}, drops={drops}")


if __name__ == "__main__":
    main()
