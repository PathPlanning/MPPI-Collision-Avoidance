---
venue: IROS
year: 2025
repo: PathPlanning__MPPI-Collision-Avoidance
url: https://github.com/PathPlanning/MPPI-Collision-Avoidance
commit: 51d276d
paper: Decentralized Uncertainty-Aware Multi-Agent Collision Avoidance With Model Predictive Path Integral
languages: C++, Python
ros: none
upstream_docker: "none on master (branch develop/src has a development image, not used)"
replication_files: Dockerfile, docker/ortools_shim/CMakeLists.txt, docker/demo/{scenarios,run_suite,run_demo,summarize}.py
base_image: ubuntu:22.04
gpu_required: "no"
data: "none (scenarios are generated; the Grid and Random instances of the papers are not published, own ones were made from the text)"
demo: Circle scenario of the PeerJ 2024 paper with the authors' controller, 5 and 10 differential-drive and 2 and 5 car-like robots, checked by an independent script
run_command: "docker build -t mppi-ca:demo . && docker run --rm mppi-ca:demo"
result: partial
result_detail: "the IROS method (uncertainty, SOCP) is not published; its baseline MPPI-ORCA, which this code is: makespan 4.5 % (Circle) and 1.7 % (Random) from Fig. 3, but 0 of 240 runs with a collision (paper 15 % and 3.2 %); PeerJ 2024 paper: Circle 140/140 success, makespan 4.7 % from Fig. 6; car-like makespan (10.5 %, up to 25 %) and Grid success (83-100 %) miss the limits"
fixes: "official OR-Tools 9.10 binaries instead of a source build of its main branch; pybind11 installed first, because CMakeLists.txt adds xtensor-python before pybind11; submodules (SSH URLs) downloaded at the recorded commits; no upstream file changed"
image_size: 1.16 GB
build_minutes: 9
work_minutes: 400
date: "2026-12-24"
---

## Summary

**The method of the IROS 2025 paper is not in this repository.** The paper says that its source code is available at
this address, but the README announces it as "coming soon", and no branch has it. What is here is
MPPI-ORCA, the method of the authors' earlier paper (PeerJ Computer Science 2024, e2220). The IROS paper uses it as a
baseline, so only one row of its Table I can be tried. The result is therefore `partial`.

The released code builds and works well:

- **PeerJ paper.** Circle with differential-drive robots agrees with Fig. 6: 140 of 140 runs succeed and the makespan
  differs by 4.7 % on average. Random agrees too. Grid is somewhat worse than Table 1 on own instances.
  Car-like robots always succeed, but with the limits stated in the paper their makespan is up to 25 % longer than in
  Table 3 for 12 to 15 robots.
- **IROS paper, baseline row.** The makespan agrees with Fig. 3 (4.5 % on Circle, 1.7 % on Random). The collisions do
  not: the paper reports 15 % and 3.2 % of runs with a collision, here there were none in 240 runs.
- **A cause of deadlocks was found** in the Grid runs: a robot with a neighbour closer than 0.70 m discards all its samples and
  does not move, and without noise a pair of such robots stays frozen for ever. Two small changes in test copies lowered the failures from 11 to 1 in 270 runs.

## Repository

- C++17 library with pybind11 bindings (`src/`, `include/`, `python_bind/`), a simulation loop
  (`example/utils.py`) and one notebook with the Circle scenario and the parameters for both kinds of robot.
- **Which paper the code covers.** The last commit that changes code is `40d16c8` of 3 May 2024 (tag v0.2.1, the version archived
  on Zenodo for the PeerJ paper). The two later commits on master (1 October 2024, 29 July 2025) change only the README.
  `develop/src` (June 2024) moves files and adds a Docker image; the C++ files are the same.
  `develop/experiments` has only a README and `experiments` is empty.
- **What is missing for the IROS paper**: the SOCP solver, the buffers for observation and execution noise,
  the Kalman filter, the Mahalanobis or buffer cost and the ROS 2 / Gazebo controller. In the code, `computeNewDistr` is
  a linear program (SCIP) for the linear velocity only, with the note "TODO: Generalize to common dynamics using SOCP".
- The baselines ORCA-DD and B-UAVC and the instances of Grid and Random are not published either.
- One issue, open: a request to publish the code of the IROS paper on Hugging Face. No answer from the authors.

## Steps

1. Read both papers, tables and figures from the page images too. The PeerJ site answered a script with a browser check; this was
   not worked around. The paper is open access (CC BY) and was taken from the public PMC open-data bucket. Makespans
   were read from the figures: Fig. 6 of PeerJ from the image at full size, Fig. 3 of IROS from its vector paths.
2. Wrote the pass criteria (below) while the image was still building, before the first run.
3. Build. `CMakeLists.txt` fetches the main branch of OR-Tools and builds it with all its dependencies. Instead,
   `FETCHCONTENT_SOURCE_DIR_OR-TOOLS` points to a small folder that imports the official C++ binaries of v9.10
   (published 8 May 2024, the week of tag v0.2.1). No upstream file changes. At most 2 build jobs.
4. The first build stopped:
   `Could not find a package configuration file provided by "pybind11"`. `CMakeLists.txt` adds `xtensor-python` before `pybind11`, and
   `xtensor-python` then looks for an installed one. The same pybind11 commit is now installed first. (The branch
   `develop/src` has the order corrected, but there the submodule `xtensor-python` is missing.) Tested again on master: without an installed pybind11 the
   configuration stops with this message; with the line of `external/pybind11` moved before the xtensor lines it configures and builds.
5. The runs use the authors' `launch_mppi` and controller. Method parameters are those of the notebook. Step
   limit, tolerance, speed limits and noise are those stated in the papers. Collisions (centre distance under 0.6 m) and
   arrival are computed from the logged positions by `docker/demo/scenarios.py`; the authors' flags agreed in every run.
6. For the IROS row two wrappers add the noise of that paper: 0.1 m and 0.1 m/s on the neighbours only, and 0.1 m/s and
   0.2 rad/s on the executed control, clipped. Their standard deviations were checked. The published loop can
   add observation noise, but also to the own state, and has no execution noise.
7. After two criteria had failed, side runs looked for a reason (see "Side runs"). They do not change the criteria.

Pass criteria, not changed afterwards:

| | Target | Limits | Outcome |
| --- | --- | --- | --- |
| A | PeerJ Fig. 6, Circle, differential drive, 2-15 robots, 10 runs each | success ≥ 97 %, no collision, makespan within 10 % on average and 15 % each | PASS |
| B | PeerJ Table 3, Circle, car-like, same runs | same | **FAIL** (10.5 % on average, up to 24.9 %) |
| C | PeerJ Table 1, Grid, own instances, 10 × 3 runs per case | the eight cases of 99-100 %: ≥ 95 %; 16 dense (93 %): ≥ 83 %; no collision | **FAIL** (9 dense 93.3 %, 16 medium 90 %) |
| D | PeerJ Table 2 and Fig. 10, Random, own instances, 10 × 1 runs | success ≥ 98 %, no collision, makespan within 10 % each | PASS |
| E | IROS Table I and Fig. 3, row MPPI-ORCA, Circle, 140 runs | success 85 ± 8.5 %, collisions 15 ± 8.5 %, makespan within 10 % | **FAIL** (no collision; makespan within the limit) |
| F | same row, Random, own instances, 10 × 2 runs | success 96.8 ± 5 %, makespan within 10 % each | PASS (but no collision, paper 3.2 %) |

## Result

Makespan in steps of 0.1 s, mean of the successful runs; 10 runs per number of robots.

| Robots | PeerJ Fig. 6 | here | PeerJ Table 3 (car-like) | here, v_min -1.0 | here, v_min -0.2 (5 runs) | IROS Fig. 3 (MPPI-ORCA) | here |
| --- | --- | --- | --- | --- | --- | --- | --- |
| 2 | 133 | 129.0 | 166.8 | 150.1 | 144.6 | 138 | 131.9 |
| 3 | 140 | 131.1 | 169.8 | 165.7 | 162.8 | 141 | 142.7 |
| 4 | 144 | 135.2 | 193.4 | 187.0 | 152.0 | 156 | 147.3 |
| 5 | 146 | 146.3 | 211.2 | 206.3 | 179.2 | 168 | 159.1 |
| 6 | 169 | 169.7 | 216.8 | 225.4 | 194.6 | 173 | 177.4 |
| 7 | 172 | 179.5 | 247.0 | 261.7 | 220.8 | 214 | 197.8 |
| 8 | 183 | 195.1 | 276.6 | 285.3 | 250.4 | 197 | 208.5 |
| 9 | 195 | 195.0 | 285.4 | 312.9 | 243.0 | 209 | 217.7 |
| 10 | 210 | 216.5 | 298.7 | 328.4 | 284.0 | no point | 245.6 |
| 11 | 207 | 224.7 | 319.4 | 352.3 | 321.4 | no point | 267.6 |
| 12 | 223 | 215.4 | 342.0 | 394.4 | 321.4 | no point | 269.6 |
| 13 | 222 | 242.3 | 355.5 | 444.0 | 340.0 | no point | 295.3 |
| 14 | 231 | 248.7 | 368.7 | 446.9 | 365.8 | no point | 296.1 |
| 15 | 237 | 252.4 | 392.7 | 488.2 | 388.0 | no point | 320.5 |

Success was 100 % in all these Circle runs, without a collision (standard deviation of the makespan 1-70 steps). The papers report 100 % for the PeerJ columns and 85 % for the IROS column.

Random, own instances:

| Robots | PeerJ Fig. 10 | here (10 runs) | IROS Fig. 3 | here (20 runs) |
| --- | --- | --- | --- | --- |
| 5 | 183 | 189.6 | 188.5 | 193.2 |
| 10 | 213 | 210.9 | 216.2 | 214.9 |
| 15 | 229 | 217.2 | 231.6 | 227.6 |
| 20 | 234 | 232.6 | 238.6 | 237.1 |
| 25 | 240 | 232.6 | 243.7 | 251.8 |

Success 100 % in all 150 runs; the papers have 99.8-100 % (PeerJ Table 2) and 96.8 % (IROS Table I).

Grid, own instances, success rate of 30 runs per case (standard error up to 7 points; the 10 instances are shared, so the
real uncertainty is larger):

| Robots | Cell | PeerJ Table 1 | here | here, changed copy (`rad_eps` once, see "Deadlock") |
| --- | --- | --- | --- | --- |
| 4 | sparse, medium, dense | 100, 100, 100 | 100, 100, 100 | 100, 100, 100 |
| 9 | sparse, medium, dense | 100, 100, 99 | 100, 100, 93.3 | 100, 100, 96.7 |
| 16 | sparse, medium, dense | 100, 100, 93 | 96.7, 90.0, 83.3 | 100, 100, 100 |

All failures are timeouts; there was no collision in any run of the suites. The smallest distance in the 840 runs of the suites was 0.645 m
(limit 0.600 m).

Default demo (`docker run`), about 5 minutes with 2 CPUs. It passes if every run succeeds and each mean of 5 runs is within 20 % of the paper. The first
version had 3 runs and 15 %; both of its runs gave PASS, but one mean was at 13.9 %, and drawing 3 of our runs at random shows that about one demo in ten would fail by
chance. So 5 runs and 20 % were chosen after the results were known (chance of a failure about 1 %). Output of the version below:

```
[demo] circle_dd N=5: makespan 166.8 steps, paper 145.9 (+14.3 %)
[demo] circle_dd N=10: makespan 218.8 steps, paper 209.5 (+4.4 %)
[demo] circle_car N=2: makespan 149.2 steps, paper 166.8 (-10.6 %)
[demo] circle_car N=5: makespan 212.4 steps, paper 211.2 (+0.6 %)
[demo] RESULT: PASS
```

### Side runs

- **Car-like robots.** The paper states v_min = -1.0 m/s; the notebook has -0.2 m/s for car-like robots. With
  -0.2 (5 runs each) the makespan is within 6 % of Table 3 for 10 to 15 robots, where -1.0 gives 10-25 % more, but it is 9-21 % too
  short for 4 to 9 robots, where -1.0 is within 10 %. The average difference is 8.4 % and 10.5 %.
  So neither value reproduces the whole row, and the settings behind Table 3 stay open.
- **Differential drive.** The notebook has -0.01 m/s instead of -1.0 m/s. With that value (5 runs each) the makespan differs from Fig. 6 by
  3.6 % on average (4.7 % with -1.0), but 2 of 70 runs ended in a timeout, both with a
  frozen pair as described below. Both values are compatible with Fig. 6.
- **Collisions of the IROS baseline.** Without the safety buffer (`rad_eps` 0 instead of 0.05 m) 2 of 70 Circle runs had a collision
  (2.9 %, both with 14 robots), still far from 15 %. Which settings did the paper use for this row? It gives neither the
  buffer nor the sampling parameters of the baseline.
- **Deadlock.** `multiAgentCost` (`src/controller.cpp:381`) discards a trajectory if a neighbour is closer than
  2r + 2·`rad_eps` = 0.70 m, also at step 0, the current position, which is the same for all samples. The ORCA constraint uses
  2r + `rad_eps` = 0.65 m, because only the own radius is enlarged, so it lets robots come closer than 0.70 m. Then
  every sample is discarded, the control is zero, and without noise nothing changes any more. In the Grid runs all 19430 robot-steps
  below 0.70 m were a complete standstill, and all 11 failed runs end with such a frozen pair. With noisy positions, as in the
  IROS runs, the pair gets free again.
  - *Minimal case*: two robots at rest, 5 distances, 4 headings, goals behind each other or in opposite directions, 3 runs of 150 steps each
    (24 runs per distance). The published code never moved a robot at 0.61, 0.64, 0.67 and 0.69 m (0 of 96 runs), not even with free space
    ahead and the goals apart; at 0.72 m all 24 runs arrived.

    | Test copy | 0.61 m | 0.64 m | 0.67 m | 0.69 m | 0.72 m |
    | --- | --- | --- | --- | --- | --- |
    | published code (also with `v_min` -0.01: 22 at 0.72 m) | 0 | 0 | 0 | 0 | 24 |
    | `rad_eps` once in line 381 | 0 | 0 | 24 | 24 | 24 |
    | no check at step 0 | 6 | 6 | 9 | 12 | 24 |
    | ORCA constraint with 2·`rad_eps` too | 0 | 0 | 0 | 0 | 24 |
    | discard only samples that come closer than the current distance | 24 | 24 | 24 | 24 | 24 |
    | published code, `MA_EXCLUDE_COLLISION_TRAJ` = False | 9 | 17 | 17 | 21 | 23 |

    (Runs of 24 in which both robots arrived.) No run collided, except with `MA_EXCLUDE_COLLISION_TRAJ` = False (33 of 120): the rule itself is useful, and switching it off is no
    solution. Leaving out step 0 alone is not enough, because one step sideways or a turn does not reach 0.70 m.
  - *Grid, 270 runs each*: `rad_eps` once: 1 failure instead of 11 (that pair stood at 0.617 m, below the lower limit too), no collision.
    Discarding only samples that come closer: also 1 failure instead of 11, no collision, smallest distance 0.672 m (0.617 m with the other
    change); the failed run is not a frozen pair: no two robots were closer than 0.70 m at the end and all robots were moving.
    The same copy on Circle (5 runs for 2 to 15 robots): 70 of 70 successful, no collision, makespan 4.6 % from Fig. 6 on average (15 robots 17 %).
- **Other readings of the noise in the IROS paper** (Circle, 5 runs for 2 to 15 robots, 70 runs each; tested after criterion E had failed).
  The text (Section VI-A) was read again on the page image and agrees with our wrappers: covariance diag(0.1, 0.1)², so standard deviation 0.1, on the
  positions and velocities of the neighbours; full knowledge of the own state (Section III); execution noise first, limits afterwards
  (eq. 31); 0.999 for the baseline. The buffer of the baseline is not given.

  | Setting (all others as in criterion E) | Runs with a collision | Makespan, 2 to 9 robots |
  | --- | --- | --- |
  | as in the text (criterion E, 140 runs) | 0 % | 132, 143, 147, 159, 177, 198, 209, 218 |
  | own state noisy too (option of the published loop) | 1 of 70 (1.4 %) | 133, 141, 150, 171, 195, 204, 235, 235 |
  | the same and `rad_eps` = 0 | 2 of 70 (2.9 %) | 131, 135, 152, 170, 180, 204, 224, 216 |
  | 0.1 and 0.2 read as variances (standard deviation 0.32 and 0.45) | 41 of 70 (59 %) | 149, 162, 206, 232, 329, 286, 371, none |
  | one noise value per neighbour, kept for the whole run | 7 of 70 (10 %) | 133, 137, 146, 166, 173, 185, 192, 206 |
  | `MA_EXCLUDE_COLLISION_TRAJ` = False (penalty only) | 5 of 70 (7 %) | 132, 137, 142, 154, 196, 206, 194, 218 |
  | IROS paper | 15 % | 138, 141, 156, 168, 173, 214, 197, 209 |

  The last two settings come closest to the paper: they give collisions with nearly the makespan of Fig. 3. Random, own instances, 50 runs
  each: no collision with either (paper 3.2 %). The notebook has True for the option and the
  text does not mention a noise that is kept, so this shows only which details could matter, and neither explains the Random value. None of the settings was in the criteria, and criterion E stays failed.

## How to reproduce

```bash
git clone -b osrr-docker https://github.com/OpenSourceRoboticsRepos/PathPlanning__MPPI-Collision-Avoidance.git
cd PathPlanning__MPPI-Collision-Avoidance
docker build -t mppi-ca:demo .
docker run --rm mppi-ca:demo                       # short demo, about 5 minutes
mkdir -p <out> && chmod 777 <out>
docker run --rm -v <out>:/out mppi-ca:demo \
    python3 /mppi/docker/demo/run_suite.py circle_dd --runs 10 --jobs 2 --out /out
docker run --rm -v <out>:/out mppi-ca:demo python3 /mppi/docker/demo/summarize.py /out/circle_dd.csv
```

The suites were run with the branch `osrr-replication` of the same fork; `osrr-docker` differs only in the number of runs and the limit of the demo.
Other suites: `circle_car --runs 10`, `grid --runs 3`, `random --runs 1`, `iros_circle --runs 10`, `iros_random --runs 2`; side runs with
`--v-min -0.2`, `--v-min -0.01` and `--rad-eps 0`. All suites together took 4.5 hours with 2 CPUs.

## Limitations / notes

- **Not run, because the code is not published:** the IROS method ("Ours" in Table I and Fig. 3), the Gazebo experiment
  with ten TurtleBots (Fig. 4), and the baselines ORCA-DD and B-UAVC of both papers.
- **Not run for other reasons:** PeerJ Table 4 (the learning-based method needs training; the distance between its two circles is
  not given), Table 5 and Fig. 17 (robots of two sizes with noise; the sampling parameters for the 3 m/s robots are not given),
  and the travelled distances of Figs. 12-14.
- Grid and Random are own instances with fixed seeds, made from the text; fewer launches than in the papers (30 instead
  of 100 per Grid case; 10 instances instead of 50 for PeerJ Random).
- The controller seeds itself with process id × clock time and has no interface for a seed, so runs cannot be repeated exactly.
  Each run used a new process.
- Fig. 3 of the IROS paper shows a point only if more than 50 % of the runs succeeded, and MPPI-ORCA has points only for 2 to 9 robots.
  Then the mean success over 2 to 15 robots could be at most (8 × 100 + 6 × 50) / 14 = 78.6 %, but Table I gives 85 %. In our runs 10 to 15 robots always succeeded.
- Fig. 8 of PeerJ (Grid makespan, 430-620 steps for MPPI-ORCA and up to 1390 for ORCA-DD, above the limit of 1000 steps)
  cannot be a mean over runs as described, so it was not compared. Our means are 42-323 steps.
- The IROS runs use the 0.999 quantile stated in the paper (`k_alpha` -3.09); the others the notebook's -2.96.
- Containers ran with `--cpus=2`. A robot needs about 10-15 ms per step (car-like 25-30 ms), below the 100 ms of a step; other
  jobs ran on the machine, so times are only indicative.
- No upstream file was changed.

## Reviewer note (2026-12-24)

Success, collisions, smallest distance and makespan of all six suites (840 runs) and the four side runs were computed again from the CSV files with a
separate script; every value agrees (makespan difference 4.7, 10.5, 2.7, 4.5 and 1.7 %, Grid 259 of 270, changed copy 269 of 270). The two limits of 0.70 and
0.65 m were read in the source. Upstream has four branches and one issue (release on Hugging Face); none holds the method of the IROS paper.
The result is **partial**: the code is the baseline row of the IROS paper, and three of the six criteria failed.
