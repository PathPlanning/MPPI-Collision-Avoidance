"""Summary of run_suite.py CSV files next to the values of the papers.

usage: summarize.py FILE.csv [FILE.csv ...]
"""

import csv
import sys

import numpy as np

from scenarios import MAKESPAN


def summarize(path):
    with open(path, newline="", encoding="utf-8") as file:
        rows = list(csv.DictReader(file))
    suite = rows[0]["suite"]
    paper = MAKESPAN.get(suite, {})
    print(f"== {path}: {suite}, {len(rows)} runs")
    print("agents cell    runs success% collided% timeout% makespan   sd  paper  diff%"
          "  min_dist between")
    errors = []
    for key in sorted({(int(r["agents"]), r["cell"]) for r in rows}):
        group = [r for r in rows if (int(r["agents"]), r["cell"]) == key]
        good = np.array([int(r["arrival_step"]) for r in group if r["success"] == "1"])
        hit = np.mean([int(r["pair_collision_steps"]) > 0 for r in group])
        ok = len(good) / len(group)
        mean = good.mean() if good.size else float("nan")
        std = good.std(ddof=1) if good.size > 1 else 0.0
        ref = paper.get(key[0], float("nan"))
        diff = 100 * (mean / ref - 1)
        if np.isfinite(diff):
            errors.append(abs(diff))
        print(f"{key[0]:6d} {key[1]:7s} {len(group):4d} {100 * ok:8.1f} {100 * hit:9.1f}"
              f" {100 * (1 - ok - hit):8.1f} {mean:8.1f} {std:5.1f} {ref:6.1f} {diff:6.1f}"
              f" {min(float(r['min_dist']) for r in group):9.3f}"
              f" {min(float(r['min_dist_between_steps']) for r in group):7.3f}")
    good = np.mean([int(r["success"]) for r in rows])
    hit = np.mean([int(r["pair_collision_steps"]) > 0 for r in rows])
    agree = sum(int(r["authors_flag"]) == (int(r["arrival_step"]) >= 0)
                and int(float(r["authors_collisions"])) == int(r["pair_collision_steps"])
                for r in rows)
    print(f"all: success {100 * good:.1f} %, runs with collision {100 * hit:.1f} %, "
          f"standard error {100 * np.sqrt(good * (1 - good) / len(rows)):.1f} points; "
          f"authors' flags agree with this check in {agree}/{len(rows)} runs")
    if errors:
        print(f"makespan: mean |diff| {np.mean(errors):.1f} %, max {np.max(errors):.1f} %")
    seconds = sum(float(r["seconds"]) for r in rows)
    steps = sum(int(r["agents"]) * int(r["steps"]) for r in rows)
    print(f"time per agent step {1000 * seconds / steps:.1f} ms\n")


if __name__ == "__main__":
    for name in sys.argv[1:]:
        summarize(name)
