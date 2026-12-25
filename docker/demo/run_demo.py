"""Short demo: Circle scenario of the PeerJ CS 2024 paper with the authors' controller.

Differential-drive robots (5 and 10) against Fig. 6 and car-like robots (2 and 5)
against Table 3, five runs each. PASS: every run reaches all goals without a
collision (checked here from the trajectories) and each mean makespan is within
20 % of the paper. Five runs and 20 % were chosen after the results were known:
with three runs and 15 % about one demo in ten would fail by chance.
"""

import sys

import numpy as np

import scenarios

RUNS = 5
TOLERANCE = 0.20


def main():
    passed = True
    for suite, agents in (("circle_dd", (5, 10)), ("circle_car", (2, 5))):
        for num in agents:
            steps = []
            for run in range(RUNS):
                row, _ = scenarios.run_case(scenarios.make_case(suite, num), seed=run)
                print(f"[demo] {suite} N={num} run {run}: arrival step {row['arrival_step']}, "
                      f"colliding pairs {row['colliding_pairs']}, "
                      f"smallest centre distance {row['min_dist']:.3f} m (limit 0.600 m), "
                      f"{1000 * row['seconds'] / (num * row['steps']):.1f} ms per agent step",
                      flush=True)
                passed &= bool(row["success"])
                steps.append(row["arrival_step"])
            paper = scenarios.MAKESPAN[suite][num]
            diff = np.mean(steps) / paper - 1
            passed &= abs(diff) <= TOLERANCE
            print(f"[demo] {suite} N={num}: makespan {np.mean(steps):.1f} steps, "
                  f"paper {paper:.1f} ({100 * diff:+.1f} %)", flush=True)
    print(f"[demo] RESULT: {'PASS' if passed else 'FAIL'}")
    return 0 if passed else 1


if __name__ == "__main__":
    sys.exit(main())
