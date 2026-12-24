"""Scenarios, parameters and an independent trajectory check for the replication.

Method parameters are the ones of example/example.ipynb. Scenario values (step
limit, goal tolerance, speed limits, noise) are the ones stated in the papers.
The Grid and Random instances of the papers are not published: they are generated
here from the text, with fixed seeds.
"""

import numpy as np

import dyn_models
import utils
from params_names import (
    AGENT_SIZE, CONTROL_COV, CONTROL_MEAN, DIFF_DRIVE_V_MAX, DIFF_DRIVE_V_MIN,
    DIFF_DRIVE_W_MAX, DIFF_DRIVE_W_MIN, DIST_BETWEEN_AXLES, EXP_TIME_STEP,
    INIT_VALUE, K_ALPHA, MA_COLLISION_WEIGHT, MA_COST_EN, MA_DIST_THREASHOLD,
    MA_DIST_WEIGHT, MA_EN_CLOSE_TO_GOAL_DIST, MA_EN_CLOSE_TO_GOAL_TS,
    MA_EXCLUDE_COLLISION_TRAJ, MAX_EXP_STEPS, ORCA_RESPONSIBILITY_FACTOR,
    ORCA_TIME_BOUNDARY, RAD_EPS, RUNNING_COST_WEIGH, SAMPLE_BATCH_SIZE,
    SAMPLE_TIME_STEPS, SOFTMAX_TEMPERATURE, TERMINAL_LOOKAHEAD_DISTANCE,
    TERMINAL_WEIGHT, TIME_STEP, USE_CAR_LIKE_DYN, VELOCITY_COST_CLOSE_TO_GOAL_DIST,
    VELOCITY_COST_WEIGHT, VISIBILITY_RADIUS, XY_GOAL_TOLERANCE,
)

DT = 0.1
RADIUS = 0.3
AXLES = 0.2

# PeerJ CS 2024 e2220, Table 3 (car-like robots, Circle), average makespan in steps.
PEERJ_TABLE3 = dict(zip(range(2, 16), (
    166.8, 169.8, 193.4, 211.2, 216.8, 247.0, 276.6,
    285.4, 298.7, 319.4, 342.0, 355.5, 368.7, 392.7)))
# PeerJ CS 2024, Fig. 6 (differential drive, Circle), MPPI-ORCA, read from the image.
PEERJ_FIG6 = dict(zip(range(2, 16), (
    133.4, 140.1, 143.6, 145.9, 168.6, 172.3, 182.8,
    195.1, 209.5, 207.2, 222.7, 221.5, 230.6, 236.7)))
# PeerJ CS 2024, Fig. 10 (Random), MPPI-ORCA, read from the image.
PEERJ_FIG10 = {5: 183.0, 10: 213.0, 15: 229.0, 20: 234.0, 25: 240.0}
# IROS 2025, Fig. 3, baseline MPPI-ORCA, from the vector paths of the figure.
IROS_FIG3_CIRCLE = dict(zip(range(2, 10), (
    137.6, 140.8, 155.6, 167.8, 172.6, 213.7, 197.3, 208.6)))
IROS_FIG3_RANDOM = {5: 188.5, 10: 216.2, 15: 231.6, 20: 238.6, 25: 243.7}
MAKESPAN = {"circle_dd": PEERJ_FIG6, "circle_car": PEERJ_TABLE3, "random": PEERJ_FIG10,
            "iros_circle": IROS_FIG3_CIRCLE, "iros_random": IROS_FIG3_RANDOM}


def method_params(car=False):
    """MPPI parameters of the two cells of example.ipynb."""
    params = {
        TIME_STEP: DT,
        INIT_VALUE: np.zeros(2),
        CONTROL_MEAN: np.zeros(2),
        SAMPLE_BATCH_SIZE: 700,
        RUNNING_COST_WEIGH: 395.0,
        SOFTMAX_TEMPERATURE: 0.25,
        MA_COST_EN: True,
        USE_CAR_LIKE_DYN: car,
        K_ALPHA: -2.96,
        RAD_EPS: 0.05,
        VELOCITY_COST_WEIGHT: 0.5,
        TERMINAL_LOOKAHEAD_DISTANCE: 2.0,
        MA_EN_CLOSE_TO_GOAL_DIST: 1.0,
        MA_EN_CLOSE_TO_GOAL_TS: 3,
        ORCA_TIME_BOUNDARY: 1.0,
        ORCA_RESPONSIBILITY_FACTOR: 0.5,
        MA_EXCLUDE_COLLISION_TRAJ: True,
    }
    if car:
        params.update({
            SAMPLE_TIME_STEPS: 50,
            CONTROL_COV: np.diag([0.035, 0.03]),
            TERMINAL_WEIGHT: 2000,
            MA_DIST_WEIGHT: 1550,
            MA_COLLISION_WEIGHT: 1e8,
            MA_DIST_THREASHOLD: 4.0,
            DIST_BETWEEN_AXLES: AXLES,
            VELOCITY_COST_CLOSE_TO_GOAL_DIST: 0.3,
        })
    else:
        params.update({
            SAMPLE_TIME_STEPS: 20,
            CONTROL_COV: np.diag([1.0, 6.0]),
            TERMINAL_WEIGHT: 1600,
            MA_DIST_WEIGHT: 750,
            MA_COLLISION_WEIGHT: 1e7,
            MA_DIST_THREASHOLD: 3.5,
            VELOCITY_COST_CLOSE_TO_GOAL_DIST: 0.4,
        })
    return params


def agent_params(v_min, w_max):
    return {VISIBILITY_RADIUS: 100.0, AGENT_SIZE: RADIUS,
            DIFF_DRIVE_V_MAX: 1.0, DIFF_DRIVE_V_MIN: v_min,
            DIFF_DRIVE_W_MAX: w_max, DIFF_DRIVE_W_MIN: -w_max}


def grid_instance(agents_num, cell, seed):
    """Agents on a square grid, goals are a random permutation, heading zero."""
    side = int(round(np.sqrt(agents_num)))
    axis = (np.arange(side) - (side - 1) / 2) * cell
    cells = np.array([(x, y) for y in axis for x in axis])
    order = np.random.default_rng(seed).permutation(agents_num)
    start = np.zeros((agents_num, 5))
    goal = np.zeros((agents_num, 5))
    start[:, :2] = cells
    goal[:, :2] = cells[order]
    return start, goal


def random_instance(agents_num, seed, area=20, listed=25):
    """First agents of a list of 25 start/goal pairs in 1 m cells of a 20 m area.

    No start or goal cell equals or touches a start or goal cell of another agent.
    """
    rng = np.random.default_rng(seed)
    blocked = np.zeros((area + 2, area + 2), dtype=bool)
    start = np.zeros((listed, 5))
    goal = np.zeros((listed, 5))
    for agent in range(listed):
        free = np.argwhere(~blocked[1:-1, 1:-1])
        first, second = free[rng.choice(len(free), 2, replace=False)]
        start[agent, :2] = first + 0.5
        goal[agent, :2] = second + 0.5
        start[agent, 2] = rng.uniform(-np.pi, np.pi)
        for row, col in (first, second):
            blocked[row:row + 3, col:col + 3] = True
    return start[:agents_num], goal[:agents_num]


class NoisyDiffDrive(dyn_models.DiffDriveDyn):
    """Execution noise of the IROS 2025 paper, eq. (31) and (32)."""

    def __init__(self, std, v_min, w_max):
        self.std = np.asarray(std)
        self.low = np.array([v_min, -w_max])
        self.high = np.array([1.0, w_max])

    def dynamic_model(self, state, control, dt):
        noisy = np.clip(control + np.random.normal(0.0, self.std), self.low, self.high)
        return super().dynamic_model(state, noisy, dt)


class NoisyNeighbours:
    """Wraps the authors' controller: only neighbour positions and velocities are
    noisy (launch_mppi can only add noise to the own state as well)."""

    def __init__(self, controller, std):
        self._controller = controller
        self._std = std

    def __getattr__(self, name):
        return getattr(self._controller, name)

    def next_step(self, state, neighbours, sizes, goal):
        noisy = neighbours + np.random.normal(0.0, self._std, neighbours.shape)
        return self._controller.next_step(state, noisy, sizes, goal)


def check_trajectory(log, goals, tolerance, radius=RADIUS):
    """Independent check from the logged positions (steps x agents x 5)."""
    pos = np.asarray(log, dtype=float)[:, :, :2]
    far = np.linalg.norm(pos - goals[None, :, :2], axis=2) > tolerance
    arrived = np.flatnonzero(~far.any(axis=1))
    first, second = np.triu_indices(pos.shape[1], k=1)
    rel = pos[:, first] - pos[:, second]
    dist = np.linalg.norm(rel, axis=2)
    # Smallest distance on the straight segments between two steps.
    seg = np.diff(rel, axis=0)
    length2 = np.maximum((seg ** 2).sum(axis=2), 1e-15)
    frac = np.clip(-(rel[:-1] * seg).sum(axis=2) / length2, 0.0, 1.0)
    between = np.linalg.norm(rel[:-1] + frac[:, :, None] * seg, axis=2)
    path = np.linalg.norm(np.diff(pos, axis=0), axis=2).sum(axis=0)
    return {
        "arrival_step": int(arrived[0]) if arrived.size else -1,
        "pair_collision_steps": int((dist < 2 * radius).sum()),
        "colliding_pairs": int((dist < 2 * radius).any(axis=0).sum()),
        "min_dist": float(dist.min()),
        "min_dist_between_steps": float(min(between.min(), dist.min())),
        "path_mean": float(path.mean()),
    }


def make_case(suite, agents_num, instance=0, cell=0.0, v_min=None, rad_eps=None):
    """Everything launch_mppi needs for one instance of a suite."""
    car = suite == "circle_car"
    noisy = suite.startswith("iros")
    if v_min is None:
        v_min = -1.0  # stated in both papers; the notebook has -0.01 and -0.2
    w_max = np.pi / 3 if car else 2.0
    tolerance = 0.4 if noisy else 0.3
    if "circle" in suite:
        start, goal = utils.circle_instance(6.0, agents_num)
    elif suite == "grid":
        start, goal = grid_instance(agents_num, cell, 1000 + instance)
    else:
        start, goal = random_instance(agents_num, 2000 + instance)
    params = method_params(car)
    if rad_eps is not None:
        params[RAD_EPS] = rad_eps
    if noisy:
        params[K_ALPHA] = -3.0902  # 0.999 quantile, delta_u of the IROS paper
        models = [NoisyDiffDrive((0.1, 0.2), v_min, w_max) for _ in range(agents_num)]
    elif car:
        models = [dyn_models.CarLikeDyn(AXLES) for _ in range(agents_num)]
    else:
        models = [dyn_models.DiffDriveDyn() for _ in range(agents_num)]
    return {
        "start": start, "goal": goal, "params": params, "models": models,
        "agents": [agent_params(v_min, w_max)] * agents_num,
        "exp": {MAX_EXP_STEPS: 1000, EXP_TIME_STEP: DT, XY_GOAL_TOLERANCE: tolerance},
        "tolerance": tolerance, "neighbour_std": 0.1 if noisy else 0.0,
    }


def run_case(case, seed):
    """Runs the authors' launch_mppi. Returns the result row and the state log.

    The seed fixes only the simulated noise: the C++ controller seeds itself with
    process id times clock time and has no interface for a seed.
    """
    original = utils.mppi_ca_cpp.Controller
    if case["neighbour_std"] > 0:
        utils.mppi_ca_cpp.Controller = lambda: NoisyNeighbours(
            original(), case["neighbour_std"])
    try:
        flag, collisions, steps, seconds, log = utils.launch_mppi(
            case["start"], case["goal"], len(case["start"]), case["agents"],
            case["params"], case["exp"], case["models"], seed=seed)
    finally:
        utils.mppi_ca_cpp.Controller = original
    log = np.stack(log).astype(float)
    row = {"authors_flag": int(flag), "authors_collisions": collisions,
           "steps": steps, "seconds": round(seconds, 2)}
    row.update(check_trajectory(log, case["goal"], case["tolerance"]))
    row["success"] = int(row["arrival_step"] >= 0 and row["pair_collision_steps"] == 0)
    return row, log
