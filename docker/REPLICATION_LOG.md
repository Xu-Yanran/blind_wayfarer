---
venue: IROS
year: 2025
repo: Xu-Yanran__blind_wayfarer
url: https://github.com/Xu-Yanran/blind_wayfarer
commit: ecd1764
paper: "Blind-Wayfarer: A Minimalist, Probing-Driven Framework for Resilient Navigation in Perception-Degraded Environments"
languages: Python
ros: "none for the simulator (ROS 2 Humble for the robot code, not run)"
upstream_docker: none
replication_files: Dockerfile, docker/run_trials.py
base_image: python:3.10-slim-bookworm
gpu_required: "no"
data: "synthetic, as in the paper: random forests made by the authors' generator"
demo: "Forest-Pledge and LevyWalk in 20 random forests, headless; --full runs the paper's 1000 trials per algorithm"
run_command: "docker build -t osrr/xu-yanran__blind_wayfarer:demo . && docker run --rm osrr/xu-yanran__blind_wayfarer:demo"
result: success
result_detail: "1000 trials per algorithm (500 forests x 2 noise seeds): Forest-Pledge escapes in 997/1000 = 99.7 % (paper 99.7 %), path 82.5 +- 40.3 m (paper 81.3 +- 29.3 m); LevyWalk trapped in 13.2 % (paper about 12 %, read from Fig. 4), path 235.3 +- 204.2 m (paper 247.5 +- 223.7 m). A second set with other forests and noise seeds: 999/1000, 80.0 m; LevyWalk 12.8 %, 241.1 m. The other 8 algorithms and the robot trials are not covered"
fixes: "headless runner that imports the authors' files unchanged; 90 Hz limit removed; the authors' end conditions applied from outside, because the agents' loops never check them; faster pixel lookup with identical results"
image_size: 464 MB
build_minutes: 1
work_minutes: 55
date: "2026-12-24"
---

## Summary

The main claim of the paper is reproduced. In 1000 simulated trials, Forest-Pledge reaches the destination line in 997, which is the
paper's 99.7 %. The LevyWalk baseline is also close to the paper. The paper does not give its seeds, so the exact match of 99.7 % is
partly luck: a second set of 1000 trials with other forests and other noise seeds gives 999, that is 99.9 %.

The repository has 2 of the 10 algorithms of Fig. 4, and code for the real rover, which needs the hardware and was not run.

## Repository

- `simulator/`: a 2D simulator in pygame, a random map generator, and two agents (`forest_pledge.py`, `levy_walk.py`).
- `robot_deployment/`: a ROS 2 node and a hardware layer (compass, optical flow, motors), without a ROS package.
- Not in the repository: Pledge, Rand-, CV-, OO- and Levy-Pledge, CV-Levy, CV-React, OO-React, the seeds, and any batch or evaluation script.

## Steps

1. **Set-up of the paper** (arXiv 2503.07492v1, Sec. IV-A; we did not read the IEEE version). A trial fails if the robot does not reach the destination line within 90 s.
   Leaving the area at the side counts as an escape, and the remaining distance is added to the path. The authors' web page says
   "1000 experiments for each algorithm", in 500 random environments, with 2 random seeds in each.
2. **Pass criterion**, written before the first run and not changed. Environment seeds 0-499, noise seeds 2025 (the default) and 2026.
   - A: Forest-Pledge success at least 99.0 % of 1000.
   - B: Forest-Pledge mean path within 10 % of 81.3 m.
   - C: LevyWalk trapped at least 5 points more often, and with a mean path at least 2 times longer.
3. **README commands.** `--alg=manual` and `--alg=forest_Pledge` both stop with `invalid choice` (`sim_main.py:22`). The working forms are
   `--manual=True` and `--alg=forest_pledge`.
4. **Runner.** `docker/run_trials.py` imports the authors' files and uses the agents' own `run()` loop. It replaces the clock object of the
   simulation, for two reasons:
   - The loop waits for 90 steps per second.
   - The loop ends only at the destination line or on two flags that are set only in `RobotSimulation.run()`, the manual mode
     (`abstract_forest_simulation.py:584,587`). A trapped robot would therefore run for ever. The runner applies the same limits:
     outside the area, or a path over 20000 px (1000 m).
5. **Time limit.** The authors' 90 s are wall-clock time, so they depend on the computer. We used the path limit instead, plus a guard of
   200000 steps for robots that hardly move. A strict 90 s at 90 steps per second (8100 steps, at most 405 m of forward motion) cannot be what the paper
   used for LevyWalk, because Fig. 4 shows LevyWalk paths up to 1000 m. We report this reading as well.
6. **Speed.** With the authors' pixel lookup (a scan of lists) we estimated 70 to 125 minutes for the LevyWalk set. The runner uses a
   dictionary with the same answers. `--original_lookup` keeps the authors' function.
7. **Checks of the runner.**
   - `--verify`: the unmodified `sim_main.py`, with its 90 Hz clock and drawing on, gives the identical trajectory in 3 of 3 runs (2111, 836 and
     1728 steps).
   - The 40 trials of the demo are identical with both lookups in all columns except the time, 5 trapped LevyWalk trials included.
   - The full set was run on two computers, and every number of the two summaries is the same, also the three failed trials.

## Result

Full set (24 to 32 minutes on 2 CPUs):

```
[demo] forest_pledge escaped 997/1000 = 99.7 % (5 of them at the side or bottom), path 82.5 +- 40.3 m, median 76.8 m; within 8100 ticks (90 s at 90 Hz): 99.6 %
[demo] levy_walk     escaped 868/1000 = 86.8 % (42 of them at the side or bottom), path 235.3 +- 204.2 m, median 167.1 m; within 8100 ticks (90 s at 90 Hz): 34.5 %
[demo] ok   A Forest-Pledge success >= 99.0 %
[demo] ok   B Forest-Pledge mean path within 10 % of 81.3 m
[demo] ok   C LevyWalk trapped >= 5 points more and mean path >= 2x
[demo] RESULT: PASS
```

| 1000 trials per algorithm | Paper | Ours |
| --- | --- | --- |
| Forest-Pledge, success | 99.7 % (abstract) | **99.7 %** (997/1000) |
| Forest-Pledge, path (mean ± SD) | 81.3 ± 29.3 m | 82.5 ± 40.3 m |
| LevyWalk, trapped | about 12 % (our reading of the bar in Fig. 4) | 13.2 % (132/1000) |
| LevyWalk, path (mean ± SD) | 247.5 ± 223.7 m | 235.3 ± 204.2 m |

- **The larger SD of Forest-Pledge comes from one trial** (environment 183, seed 2025) that escaped after 983 m. Without it: 81.6 ± 28.5 m.
- **By noise seed:** Forest-Pledge fails in 2 and 1 of 500 (2025, 2026); LevyWalk in 65 and 67 of 500.
- **The three failures** are environment 281 with both seeds, and environment 367 with seed 2025. All reached the 1000 m limit.
- **Effect of our step guard:** it ended 34 of the 132 trapped LevyWalk trials and no Forest-Pledge trial. Most of these robots hardly moved in the
  last 50000 steps, but a few were still moving slowly. If all 34 had escaped later, LevyWalk would be trapped in 9.8 %, and C would still hold.

**Second set, other seeds** (environments 500-999, noise seeds 2027 and 2028; chosen before the run, same criterion, PASS):

| 1000 trials per algorithm | Paper | First set | Second set |
| --- | --- | --- | --- |
| Forest-Pledge, success | 99.7 % | 99.7 % (997) | 99.9 % (999) |
| Forest-Pledge, path | 81.3 ± 29.3 m | 82.5 ± 40.3 m | 80.0 ± 32.2 m |
| LevyWalk, trapped | about 12 % | 13.2 % (132) | 12.8 % (128) |
| LevyWalk, path | 247.5 ± 223.7 m | 235.3 ± 204.2 m | 241.1 ± 221.0 m |

The failure of Forest-Pledge is environment 590 with seed 2027. The step guard ended 22 of the 128 trapped LevyWalk trials.

The short demo (20 forests, about 1 minute): Forest-Pledge 20/20 with 87.6 m, LevyWalk 15/20 with 329.5 m, PASS.

## How to reproduce

```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/Xu-Yanran__blind_wayfarer.git
cd Xu-Yanran__blind_wayfarer
docker build -t osrr/xu-yanran__blind_wayfarer:demo .
docker run --rm osrr/xu-yanran__blind_wayfarer:demo            # short demo, 1 to 3 minutes
docker run --rm osrr/xu-yanran__blind_wayfarer:demo --full     # 2000 trials, about 30 minutes on 2 CPUs
docker run --rm osrr/xu-yanran__blind_wayfarer:demo --verify   # comparison with the unmodified sim_main.py
# second set of seeds
docker run --rm osrr/xu-yanran__blind_wayfarer:demo --full --first_env 500 --noise_seeds 2027 2028
# slips every 40 px on average (2 m at 0.05 m per pixel) instead of 200 px
docker run --rm osrr/xu-yanran__blind_wayfarer:demo --envs 100 --slip_mean 40
```

To keep the table of all trials:

```bash
mkdir -p out
docker run --rm -v "$PWD/out:/out" -e OUT_DIR=/out --user "$(id -u):$(id -g)" osrr/xu-yanran__blind_wayfarer:demo --full
```

The container runs as a normal user, without GPU, display or network. More processes: `--jobs N`.

## Limitations / notes

- **Not covered:** the other 8 algorithms of Fig. 4 (no code), the 20 real trials and the 45 m forest escape (hardware).
- **Our choices:** the seeds, and the end of a trial (step 5). The paper does not state either exactly.
- **A trapped robot runs for ever in the original program.** The unmodified `sim_main.py` with environment 281 and noise seed 2025 was still running
  after 25 minutes and 6821 m, with both end flags false; we stopped it. With this block before the last test of both `run()` loops it stops at 1000 m,
  on the same step (15452) as in our runner, and environment 2 ends as before (2111 steps):
  ```python
  if not (0 <= self.sim.robot_x <= self.sim.WIDTH) or self.sim.robot_y > self.sim.HEIGHT:
      self.sim.lost_flag = True
  if self.sim.get_path_length() > 20000:
      self.sim.stuck_flag = True
  ```
- **The noise seed also moves the trees.** `sim_main.py` sets it before the 20 trees are placed, so `env_seed` fixes only the fallen branches.
  This agrees with the README, which says that `env_seed` changes the "main obstacles".
- **Slippage: which scale?** The paper gives Exp(0.5) m for the distance between slips. With 0.5 as the rate, the mean is 2 m, and this agrees with the
  comment in the code, "The desired mean value is 2m, 200px". But 2 m = 200 px means 0.01 m per pixel. The area (50 m = 1000 px), the
  trees (0.25 m = 5 px) and the robot (0.4 m = 8 px) all give 0.05 m per pixel, and then 200 px is 10 m and 2 m is 40 px. (`neg_exp` also adds 10 px.)
  100 forests (environments 0-99, noise seed 2025):

  | Mean between slips | Forest-Pledge | LevyWalk |
  | --- | --- | --- |
  | 200 px (the code) | 100/100, 84.1 ± 31.1 m | 88/100, 219.0 ± 188.2 m |
  | 40 px (2 m) | 100/100, 105.6 ± 44.7 m | 71/100, 269.3 ± 239.8 m |
  | 10 px (0.5 m) | 100/100, 175.6 ± 124.3 m | 59/100, 265.7 ± 252.9 m |

  The published path lengths fit the 200 px of the code. Forest-Pledge escapes in all cases, but with more slips it leaves the area more often at the
  side or bottom (61 of 100 with 40 px, all 100 with 10 px).
- **Rover code.** We only read it. The simulator resets the turning counter when the robot faces the goal within 5° (`forest_pledge.py:25`), which the paper
  gives as the difference between Forest-Pledge and Pledge. In `robot_deployment/blind_wayfarer.py` the counter only goes back to zero by turning left
  (`rotate_back`), and we found no test of the goal direction. The two rules differ when the robot faces the goal with the counter still above
  zero, for example after a full turn. The paper reports nearly the same simulated results for both algorithms.

## Reviewer note (2026-12-24)

- Image built again on a second computer. The demo, `--verify` and the full set were repeated: the summaries are the same digit by digit, and the 40 trials of the
  demo are identical to the same trials of the full set.
- The second set of seeds, the slippage test and the run of the unmodified program on environment 281 were added.
- The runner got three options (`--first_env`, `--slip_mean`, and `--noise_seeds` together with `--full`). The defaults are unchanged.
- Fig. 4 was measured again on the page image: the LevyWalk bar is at 12.3 %.
- The result stays **success**.
