#!/usr/bin/env python3
"""Headless batch runner for the Blind-Wayfarer abstract forest simulator.

The authors' files are imported unchanged. The agents' own run() loop is used;
only the pygame clock object of each simulation is replaced, from outside:
  * tick() does not wait, so the 90 Hz frame limit is gone;
  * tick() applies the end conditions that the authors wrote in
    RobotSimulation.run() but that the agents' loops never evaluate
    (robot outside the area, path longer than 20000 px).
Without the second point a trapped robot would run for ever.

For speed, is_obstacle() (a scan of a list of pixels) is also replaced by a set
lookup with the same answer. --original_lookup keeps the authors' function.

--slip_mean PX changes the mean distance between two slips (authors: 200 px). It
only scales the random draws, so the maps, the trees and the first noise values
stay the same.
"""
import argparse
import csv
import multiprocessing
import os
import random
import runpy
import shutil
import statistics
import sys
import tempfile
import time

os.environ.setdefault("SDL_VIDEODRIVER", "dummy")
os.environ.setdefault("PYGAME_HIDE_SUPPORT_PROMPT", "1")
os.environ.setdefault("MPLBACKEND", "Agg")
os.environ.setdefault("MPLCONFIGDIR", os.path.join(tempfile.gettempdir(), "mplconfig"))

SIM_DIR = os.environ.get(
    "SIM_DIR",
    os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "simulator"),
)
sys.path.insert(0, SIM_DIR)

import numpy as np  # noqa: E402
from matplotlib import pyplot as plt  # noqa: E402
from abstract_forest_simulation import RobotSimulation  # noqa: E402
from forest_pledge import ForestPledgeAgent  # noqa: E402
from levy_walk import LevyWalkAgent  # noqa: E402
from maze_generator import plot_recursive_lines  # noqa: E402

AGENTS = {"forest_pledge": ForestPledgeAgent, "levy_walk": LevyWalkAgent}
M_PER_PX = 0.05  # paper: 50 m x 50 m area; code: 1000 px x 1000 px
MAX_PATH_PX = 20000  # RobotSimulation.run()
MAX_TICKS = 200000  # guard for a robot that cannot move at all
TICKS_90S = 90 * 90  # paper's 90 s limit at the coded 90 ticks per second
FIELDS = ["alg", "env_seed", "noise_seed", "outcome", "ticks", "path_px",
          "path_m", "final_x", "final_y", "seconds"]


class FreeClock:
    """Stands in for pygame.time.Clock: no waiting, plus the end conditions."""

    def __init__(self, sim):
        self.sim = sim
        self.ticks = 0

    def tick(self, _rate=0):
        """Count one control step and set the authors' flags when it is over."""
        sim = self.sim
        self.ticks += 1
        if sim.robot_y < 0:
            return 0
        if sim.robot_x < 0 or sim.robot_x > sim.WIDTH or sim.robot_y > sim.HEIGHT:
            sim.lost_flag = True
        elif sim.get_path_length() > MAX_PATH_PX or self.ticks >= MAX_TICKS:
            sim.stuck_flag = True
        return 0


def fast_lookup(sim):
    """Return a function with the answers of RobotSimulation.is_obstacle()."""
    kinds = ((sim.obstacles, 0), (sim.obstacles_pos, 1), (sim.obstacles_neg, -1))
    table = {pixel: sign for pixels, sign in reversed(kinds) for pixel in pixels}

    def is_obstacle(position):
        sign = table.get((int(position[0]), int(position[1])))
        return [False, 0] if sign is None else [True, sign]

    return is_obstacle


def slipping(slip_mean):
    """Return the authors' simulation with another mean distance between slips."""

    class Slipping(RobotSimulation):
        """Only the mean of neg_exp() is changed."""

        def neg_exp(self, _desired_mean):
            return super().neg_exp(slip_mean)

    return Slipping


def simulate(alg, env_seed, noise_seed, original_lookup=False, slip_mean=None):
    """Same order of seeding and construction as sim_main.py."""
    simulation = slipping(slip_mean) if slip_mean else RobotSimulation
    handle, maze = tempfile.mkstemp(suffix=".png")
    os.close(handle)
    try:
        random.seed(env_seed)
        np.random.seed(env_seed)
        plot_recursive_lines()
        plt.savefig(maze)
        plt.close("all")
        random.seed(noise_seed)
        np.random.seed(noise_seed)
        sim = simulation(image_path=maze, render=False, manual=False)
    finally:
        os.remove(maze)
    sim.clock = FreeClock(sim)
    if not original_lookup:
        sim.is_obstacle = fast_lookup(sim)
    AGENTS[alg](sim).run()
    return sim


def trial(job):
    """Run one trial and return its CSV row."""
    alg, env_seed, noise_seed, original_lookup, slip_mean = job
    start = time.time()
    with open(os.devnull, "w", encoding="utf-8") as null:
        stdout, sys.stdout = sys.stdout, null
        try:
            sim = simulate(alg, env_seed, noise_seed, original_lookup, slip_mean)
        finally:
            sys.stdout = stdout
    path = sim.path_length
    if sim.robot_y < 0:
        outcome = "goal"
    elif sim.lost_flag:
        outcome = "side_exit"  # an escape in the paper, remaining distance added
        path += sim.get_remaining_distance()
    else:
        outcome = "trapped"
    return dict(zip(FIELDS, [alg, env_seed, noise_seed, outcome, sim.clock.ticks, path,
                             round(path * M_PER_PX, 2), round(sim.robot_x, 3),
                             round(sim.robot_y, 3), round(time.time() - start, 2)]))


def summarise(alg, rows):
    """Print and return success rate and path length of one algorithm."""
    rows = [r for r in rows if r["alg"] == alg]
    good = [r for r in rows if r["outcome"] != "trapped"]
    paths = [r["path_m"] for r in good] or [float("nan")]
    in_90s = sum(r["ticks"] <= TICKS_90S for r in good)
    side = sum(r["outcome"] == "side_exit" for r in rows)
    rate = 100.0 * len(good) / len(rows)
    mean = statistics.fmean(paths)
    print(f"[demo] {alg:13s} escaped {len(good)}/{len(rows)} = {rate:.1f} % "
          f"({side} of them at the side or bottom), path {mean:.1f} +- {statistics.pstdev(paths):.1f} m, "
          f"median {statistics.median(paths):.1f} m; within {TICKS_90S} ticks (90 s at 90 Hz): "
          f"{100.0 * in_90s / len(rows):.1f} %")
    return rate, mean


def verify(pairs):
    """Compare the wrapper with the unmodified sim_main.py (90 Hz, drawing on).

    Only seeds that escape can be used: sim_main.py never ends for a trapped robot.
    """
    same = True
    for alg, env_seed, noise_seed in pairs:
        with tempfile.TemporaryDirectory() as tmp:
            # sim_main.py writes its map next to itself: run it from a copy.
            copy = shutil.copytree(SIM_DIR, os.path.join(tmp, "simulator"))
            argv, sys.argv = sys.argv, ["sim_main.py", f"--alg={alg}", f"--env_seed={env_seed}",
                                        f"--noise_seed={noise_seed}"]
            start = time.time()
            try:
                original = runpy.run_path(os.path.join(copy, "sim_main.py"), run_name="__main__")["sim"]
            finally:
                sys.argv = argv
                plt.close("all")
        seconds = time.time() - start
        fast = simulate(alg, env_seed, noise_seed)
        count = len(fast.trajectory)
        # A robot that left at the side goes on in the original loop: compare up to there.
        equal = original.trajectory[:count] == fast.trajectory
        if not fast.lost_flag:
            equal = equal and len(original.trajectory) == count
        same = same and equal
        print(f"[verify] {alg} env {env_seed} noise {noise_seed}: original {len(original.trajectory)} steps in "
              f"{seconds:.0f} s, wrapper {count} steps, trajectory identical: {equal}", flush=True)
    return same


def main():
    """Parse the options, run the trials and judge them."""
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--full", action="store_true", help="500 environments x 2 noise seeds, both algorithms")
    parser.add_argument("--verify", action="store_true", help="compare with the unmodified sim_main.py on 3 runs")
    parser.add_argument("--original_lookup", action="store_true", help="authors' is_obstacle(), slower")
    parser.add_argument("--envs", type=int, default=20)
    parser.add_argument("--first_env", type=int, default=0, help="first environment seed")
    parser.add_argument("--noise_seeds", type=int, nargs="+", help="default: 2025; with --full: 2025 2026")
    parser.add_argument("--slip_mean", type=float, help="mean distance between slips in px (authors: 200)")
    parser.add_argument("--jobs", type=int, default=2)
    args = parser.parse_args()

    if args.verify:
        good = verify([("forest_pledge", 2, 2025), ("forest_pledge", 7, 2026),
                       ("levy_walk", 7, 2025)])
        print(f"[verify] RESULT: {'PASS' if good else 'FAIL'}")
        return 0 if good else 1

    if args.full:
        args.envs = 500
    noise_seeds = args.noise_seeds or ([2025, 2026] if args.full else [2025])
    envs = range(args.first_env, args.first_env + args.envs)
    jobs = [(a, e, n, args.original_lookup, args.slip_mean) for a in AGENTS for n in noise_seeds for e in envs]
    out_dir = os.environ.get("OUT_DIR") or tempfile.mkdtemp(prefix="blind_wayfarer_")
    out_file = os.path.join(out_dir, "trials.csv")
    rows = []
    start = time.time()
    with open(out_file, "w", newline="", encoding="utf-8") as handle, multiprocessing.Pool(args.jobs) as pool:
        writer = csv.DictWriter(handle, FIELDS)
        writer.writeheader()
        for row in pool.imap(trial, jobs):
            rows.append(row)
            writer.writerow(row)
            handle.flush()
            if len(rows) % max(1, len(jobs) // 10) == 0:
                print(f"[demo] {len(rows)}/{len(jobs)} trials, {time.time() - start:.0f} s", flush=True)
    print(f"[demo] results in {out_file}")
    fp_rate, fp_path = summarise("forest_pledge", rows)
    lw_rate, lw_path = summarise("levy_walk", rows)
    print("[demo] paper: Forest-Pledge 99.7 % of 1000, 81.3 +- 29.3 m; LevyWalk 247.5 +- 223.7 m")
    if args.full:
        checks = {"A Forest-Pledge success >= 99.0 %": fp_rate >= 99.0,
                  "B Forest-Pledge mean path within 10 % of 81.3 m": abs(fp_path - 81.3) <= 8.13,
                  "C LevyWalk trapped >= 5 points more and mean path >= 2x":
                      fp_rate - lw_rate >= 5.0 and lw_path >= 2 * fp_path}
    else:
        checks = {"Forest-Pledge success >= 95 %": fp_rate >= 95.0,
                  "Forest-Pledge success not below LevyWalk": fp_rate >= lw_rate,
                  "Forest-Pledge mean path shorter than LevyWalk": fp_path < lw_path}
    for name, good in checks.items():
        print(f"[demo] {'ok  ' if good else 'FAIL'} {name}")
    print(f"[demo] RESULT: {'PASS' if all(checks.values()) else 'FAIL'}")
    return 0 if all(checks.values()) else 1


if __name__ == "__main__":
    sys.exit(main())
