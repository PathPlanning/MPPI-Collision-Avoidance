"""Runs one experiment of the papers with the authors' controller.

usage: run_suite.py SUITE [--runs R] [--instances I] [--agents 2,3] [--v-min V]
                    [--rad-eps E] [--jobs J] [--out DIR] [--tag NAME]
Suites: circle_dd, circle_car, grid, random (PeerJ CS 2024), iros_circle,
iros_random (the MPPI-ORCA baseline of the IROS 2025 paper). One CSV row per run;
the logged states of all runs are stored as NPZ.
"""

import argparse
import csv
import multiprocessing
import os
import tempfile

import numpy as np

import scenarios

CELLS = {"sparse": 2.4, "medium": 1.8, "dense": 1.5}


def tasks_of(args):
    if "circle" in args.suite:
        agents, instances, cells = range(2, 16), 1, [""]
    elif args.suite == "grid":
        agents, instances, cells = (4, 9, 16), args.instances, list(CELLS)
    else:
        agents, instances, cells = (5, 10, 15, 20, 25), args.instances, [""]
    if args.agents:
        agents = [int(value) for value in args.agents.split(",")]
    return [(args.suite, num, cell, inst, args.first_run + run, args.v_min, args.rad_eps)
            for run in range(args.runs) for inst in range(instances)
            for cell in cells for num in agents]


def work(task):
    suite, num, cell, inst, run, v_min, rad_eps = task
    case = scenarios.make_case(suite, num, inst, CELLS.get(cell, 0.0), v_min, rad_eps)
    row, log = scenarios.run_case(case, seed=100000 * run + 100 * inst + num)
    head = {"suite": suite, "agents": num, "cell": cell, "instance": inst, "run": run}
    return {**head, **row}, log.astype(np.float32)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("suite", choices=("circle_dd", "circle_car", "grid", "random",
                                          "iros_circle", "iros_random"))
    parser.add_argument("--runs", type=int, default=10)
    parser.add_argument("--first-run", type=int, default=0)
    parser.add_argument("--instances", type=int, default=10)
    parser.add_argument("--agents", default="")
    parser.add_argument("--v-min", type=float, default=None)
    parser.add_argument("--rad-eps", type=float, default=None)
    parser.add_argument("--jobs", type=int, default=2)
    parser.add_argument("--out", default="")
    parser.add_argument("--tag", default="")
    args = parser.parse_args()
    out = args.out or tempfile.mkdtemp(prefix="mppi_")
    name = args.tag or args.suite
    tasks = tasks_of(args)
    print(f"{name}: {len(tasks)} runs, output in {out}", flush=True)
    logs = {}
    # A new process for every run: the controller seeds itself with pid * time.
    with multiprocessing.Pool(args.jobs, maxtasksperchild=1) as pool, \
            open(os.path.join(out, name + ".csv"), "w", newline="", encoding="utf-8") as file:
        writer = None
        for row, log in pool.imap_unordered(work, tasks, chunksize=1):
            if writer is None:
                writer = csv.DictWriter(file, row)
                writer.writeheader()
            writer.writerow(row)
            file.flush()
            key = f"n{row['agents']}_{row['cell']}_i{row['instance']}_r{row['run']}"
            logs[key] = log
            print(" ".join(f"{k}={v}" for k, v in row.items() if v != ""), flush=True)
    np.savez_compressed(os.path.join(out, name + ".npz"), **logs)
    print(f"{name}: done", flush=True)


if __name__ == "__main__":
    main()
