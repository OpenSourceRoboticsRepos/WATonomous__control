---
venue: ICRA
year: 2023
repo: WATonomous__control
url: https://github.com/WATonomous/control
commit: eef052c
paper: "Real-Time Unified Trajectory Planning and Optimal Control for Urban Autonomous Driving Under Static and Dynamic Obstacle Constraints"
languages: Python, ROS messages
ros: ROS 1 Noetic
upstream_docker: "Dockerfile broken (copies src/path_planning/feedback, which is src/feedback here)"
replication_files: CLAUDE.md, docker/Dockerfile.demo, docker/demo/, docker/patches/
base_image: ros:noetic-ros-core-focal
gpu_required: "no"
data: "none released; course digitised by us from Fig. 3 of the paper, vehicle simulated by us"
demo: "Unmodified MPC, obstacle clustering and spline classes drive our kinematic bicycle on the turn and obstacle course of the paper, with its two ablations (no road boundary, no exploration solver)"
run_command: "docker build -f docker/Dockerfile.demo -t osrr/watonomous__control:demo . && docker run --rm osrr/watonomous__control:demo"
result: partial
result_detail: "Own simulator instead of CARLA; demo prints FAIL (3 of 4 criteria met). Obstacle course 8/10 completed; without the road boundary 10/10 leave the road; without the exploration solver 0/10 completed, stopping at x = -26 m on the nominal course as in Fig. 5. Turn: lateral error 0.347 m (paper below 0.25) and lateral acceleration 4.38 m/s2 (bound 3.5). In real time through the ROS nodes with a 0.25 m grid, 13/13 obstacle runs hit a car because the ellipse fit takes 1 to 5 s"
fixes: "own Dockerfile with the right source path; packages.ros.org instead of snapshots.ros.org; casadi 3.5.5 pinned; missing pp_common not needed; stand-in for CARLA, map and global planner"
image_size: 2.5 GB
build_minutes: 2
work_minutes: 100
date: "2026-12-23"
---

## Summary

The repository holds the controller of the paper (arXiv 2209.09320, DOI 10.1109/ICRA48891.2023.10160577), but not the
CARLA scenarios, the map, the CARLA bridge or the global planner. We ran the unmodified controller classes in closed loop
with **a stand-in made by us**: a kinematic bicycle on a course digitised from Fig. 3. This cannot give `success`.

- The three qualitative claims about static obstacles are reproduced: the full method passes the course (8 of 10
  variants), without the road-boundary constraint it leaves the road (10 of 10), and without the exploration solver it
  gets stuck before the first obstacle (10 of 10).
- The turn without obstacles does not reach the paper's numbers in our simulator: lateral error 0.347 m instead of below
  0.25 m, and the lateral acceleration exceeds the comfort bound. The demo therefore prints `FAIL`.
- "Guarantees feasibility" does not hold in our runs: 234 of 669 solves on the obstacle course did not converge, and the
  controller applies the result anyway.
- As real-time ROS nodes, the released code hit an obstacle in all 13 runs with a 0.25 m occupancy grid, because the
  ellipse fit is too slow. With 0.5 m cells, 4 of 8 runs were completed.

## Repository

Two commits, one branch, no README (the first commit has a short `src/feedback/mpc/readme.md` that lists the launch
files of the CARLA set-up; the packages it starts are not in the repository), no issues, no pull requests, no licence
file. `src/feedback/mpc` has the NLP (`solver.py`), the ROS node (`controller.py`), occupancy grid to ellipses (`occupancy.py`), reference polynomials
(`spline.py`) and `config.yml`; `src/ros_msgs` has the messages. We looked through the names and descriptions of the
organisation's public repositories and found none that is evidently the simulation set-up of this paper. We did not
download CARLA because the scenarios are not available. The solver is CasADi with IPOPT and MUMPS (free).

### Differences between the paper and the code

| Paper | Released code |
| --- | --- |
| Cost term Q(1 - progress) (eq. 3) | Q(1 - progress)^2 (`solver.py`, `objPathParam`) |
| Q = 1000 within 5 m of an obstacle | switch at 5 in the normalised squared ellipse distance; for a 4.5 x 2 m car this is 5.8 m (side) to 8.5 m (front) from the car to the centre of a footprint circle (`check.log`) |
| 6 points on the footprint border | 3 circles of radius 1.122 m plus 0.5 m margin |
| Predicted trajectory for moving vehicles (Alg. 3) | not present: one fixed position per obstacle for the whole horizon |
| Exploration solver with 10x the iterations | 200 against 100, i.e. 2x (`config.yml`) |
| Not described | near the end of the reference (progress above 0.75) another cost makes the car stop |
| Not described | commands are interpolated between the first two controls at 500 Hz. During a solve the clock restarts but the old plan is still used, so the command jumps back (`odom_callback`, `interpolationCallBack`). Is this the saw-tooth of "Cmd Lon Accel" in Figs. 3-6? Not confirmed |

The model (eqs. 1-2), horizon (15 x 0.25 s), RK4, multiple shooting and the bounds of Table I agree.

## Steps

1. **Paper and figures.** There are no result tables; the numbers are in the text and in Figs. 2-6. We read the
   figures from the embedded images: lane centre, bounds and the three obstacles.
2. **Upstream Dockerfile**, tried first: fails with `"/src/path_planning/feedback": not found`.
3. **Own image** `docker/Dockerfile.demo` (2 build jobs, containers limited to 2 CPUs, no GPU).
4. **Criterion, written before the first run** (`criterion_before_first_run.txt`), never changed:
   - C1 (Fig. 2, turn): stops at the goal, `err_lat` <= 0.25 m, |commanded acceleration| <= 3.5, |lateral
     acceleration| <= 3.5 + 5 %, speed <= 8.3 m/s.
   - C2 (Fig. 3, obstacles): nominal course and at least 8 of 10 courses completed (real 4.9 x 1.86 m rectangle never
     touches a car, centre stays on the road, stops at the goal).
   - C3 (Fig. 4, no boundary): the centre leaves the road at least once, and more often than in C2.
   - C4 (Fig. 5, no exploration solver): nominal course fails, and fewer courses completed than in C2.
5. **Lockstep runs.** The ROS transport is replaced by direct calls with serialised messages; time stands still during a
   solve; the exploration answer arrives at the next MPC step. The first attempt stopped on a JSON type error in our
   script (fixed, not related to the criterion). The full run was made twice; the first was cut by our 10-minute limit after 18
   drives, and those 18 are identical to the second run apart from solve times.
6. **Sensitivity and real-time runs**, not part of the verdict. Our live node first had two start-up bugs (waiting for two
   connections; missing the first reference message), fixed before the runs quoted below, except the two valid
   nominal drives of `run_live_first_try.log`, which are included in the 13.

## Result

```
[demo] C1 turn: err_lat 0.347 m, lateral accel 4.38, speed 8.00 -> FAIL
[demo] C2 obstacles: 8/10 completed, 1 contacts -> PASS
[demo] C3 no boundary: off road 10/10 (with boundary 1/10) -> PASS
[demo] C4 no exploration solver: 0/10 completed -> PASS
[demo] RESULT: FAIL
```

| Quantity | Paper (CARLA) | Ours (stand-in, `run_full_B.log`) |
| --- | --- | --- |
| Turn: largest lateral error | below 0.25 m, about 0.23 (Fig. 2) | 0.347 m as logged by the code; 0.392 m from the true lane centre |
| Turn: largest lateral acceleration | about 3.5 m/s2 | 4.38 m/s2 |
| Turn: speed | about 8, slows to about 5 m/s | 8.0, slows to 5.6 m/s |
| Turn: largest commanded acceleration | 3.5 m/s2 | 3.58 m/s2 |
| Obstacle course, full method | completed (1 run shown) | 8 of 10; smallest gap to a car 0.06 to 0.34 m; 1 contact, 1 off the road |
| No road boundary | passes obstacle 1 outside the road | 10 of 10 leave the road, by 0.6 to 1.3 m |
| No exploration solver | stuck at obstacle 1, x about -26.5 m | 10 of 10 stuck; nominal course at x = -25.9 m |
| Solve time | below 0.25 s (Fig. 2 has a peak slightly above) | median 26 ms, largest 143 ms on the turn; at most 228 ms elsewhere (busy host, indicative) |
| Moving car at 7.5 m/s, ego 15 m/s | overtakes | overtakes in 5 of 5 initial gaps (10 to 30 m), smallest gap 0.15 to 0.77 m, without any prediction in the code (`run_dynamic.log`, exploratory) |

Baseline: a pure-pursuit follower without obstacle avoidance hits the first car; on the turn its largest offset is 1.10 m.

**Why C1 fails.** Part of it is in the formulation: the code bounds `v^2 * steer / L` (Table I) at the MPC nodes, while the
bicycle's real value uses `tan(steer)`. The rest comes between the nodes, where commands are interpolated, and from 7
of 68 solves stopped at the iteration limit during and after the turn. The degree-9 polynomial itself deviates up to 0.14 m from the lane
centre. The commanded 3.58 arises because our 100 Hz odometry triggers a solve every 0.26 s, so the interpolation goes
slightly past its end. Windows of 40 and 60 m give 0.375 and 0.371 m, so the window length alone is not the reason.
The turn radius (8 m) is our reading of a figure.

**Solver failures.** On the obstacle course, 435 of 669 solves converged, 131 reached 100 iterations, 102 were reported
infeasible, and 1 failed in restoration. In a check over four courses, 37 of 42 infeasible solves had the measured
state already inside the enlarged ellipse. The obstacle constraint is also imposed on that fixed first state, without slack, so
these problems have no solution (`check.log`).

**Sensitivity (lockstep, 10 courses each):**

| Change | Completed | Turn, lateral error |
| --- | --- | --- |
| none | 8/10 | 0.347 m |
| new plan applied 0.1 s late | 9/10 | 0.324 m |
| exploration answer after 4 steps instead of 1 | 4/10 | 0.347 m |
| actuator lags of 0.2 s and 0.1 s | 5/10 | 0.300 m |

So 8/10 is not robust; one more failure would have failed C2.

**Real time through the upstream `mpc.launch`:**

| Setting | Obstacle course completed |
| --- | --- |
| 0.25 m grid, 500 Hz interpolation (as in `config.yml`) | 0/13, all contacts |
| 0.25 m grid, all cars visible from the start | 0/4, all contacts |
| 0.25 m grid, 50 Hz | 0/4, all contacts |
| 0.5 m grid, 50 Hz | 3/4 |
| 0.5 m grid, 500 Hz | 1/4 (2 contacts, 1 off the road) |

The turn without obstacles was completed 2 of 2 times. The cause is `mvee()` in `utils.py`: it builds N x N matrices from
the corners of every occupied cell. The grid callback alone takes 1.6, 3.0 and 4.7 s for one, two and three cars at
0.25 m, and 0.10 to 0.33 s at 0.5 m (`grid_time.log`). The cell size is our choice; the paper does not give one. The same
formula without the N x N matrices gave the same ellipse (difference below 1e-15) in 0.03 s instead of 0.98 s
(`mvee_time.log`). The section "Tests of the optional patch" below has the test with the controller.

## Tests of the optional patch (2026-12-23)

`docker/patches/mvee_no_nxn.patch` changes three lines of `mvee()` in `utils.py`. It is not applied in the image. The
criteria were written before the runs.

**NumPy build.** The image uses Ubuntu's NumPy 1.17.4 with the reference BLAS. The `pip3 install` line of
`docker/pp_local_planner/Dockerfile` keeps the same package today ("Requirement already satisfied: numpy"), so that image is not faster.
With NumPy 1.24.4 from pip (OpenBLAS) the released function takes about 0.4 s per car at 0.25 m instead of 1.0 to 1.2 s.

**Same ellipse?** Criterion: difference of `A` and `c` below 1e-9 on every random car-sized cloud (4.5 x 2.0 m, any
position and yaw, 0.25 and 0.5 m cells, and uniform points).

| Version | NumPy | Clouds below 1e-9 | Largest difference of the centre |
| --- | --- | --- | --- |
| first version (`einsum`) | Ubuntu 1.17.4 | 397 of 400, failed | 2.3 mm |
| final version | Ubuntu 1.17.4 | 800 of 800, all bit-identical | 0 |
| final version | pip 1.24.4 | 753 of 800, failed | 6.4 mm |

In the three clouds of the first row, two opposite corners are equally far, and rounding decides which one `argmax` takes. The released function
changes by a similar amount (up to 3.6 mm in our check) when the same points are given in another order. The final version keeps the order of
operations of the released line. Median time per car at 0.25 m: 0.03 to 0.04 s instead of 1.0 to 1.2 s.

**Lockstep.** The full demo with the patch gives the same metrics as without it in all 31 drives, apart from solve times.

**Real time**, 0.25 m grid, 500 Hz, two rounds of 13 runs each, alternating (containers limited to 2 CPUs, host load 7 to 23):

| Code | Completed | Hit a car | Left the road |
| --- | --- | --- | --- |
| released | 0 of 26 | 26 | 0 |
| with the patch | 8 of 26 (3 + 5) | 13 | 5 |

The released code always hits the second car, whose ellipse comes too late. With the patch, most contacts are with the first car. We
did not find out why; a late answer of the exploration solver is possible, since the lockstep runs are sensitive to it.

**Obstacle constraint at k = 0.** With the constraint removed only at k = 0 (exploratory, lockstep, 10 courses), infeasible solves
fall from 102 of 669 to 50 of 654, but only 4 courses are completed instead of 8 (5 leave the road, 1 contact). So this
change alone is not an improvement here.

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/WATonomous__control.git
cd WATonomous__control
docker build -f docker/Dockerfile.demo -t osrr/watonomous__control:demo .
docker run --rm osrr/watonomous__control:demo      # about 12 min, prints FAIL
D=/ws/src/control_docker/demo
docker run --rm osrr/watonomous__control:demo $D/run_demo.sh --only dynamic
docker run --rm osrr/watonomous__control:demo $D/run_demo.sh --only turn,full --explore-steps 4
docker run --rm osrr/watonomous__control:demo $D/run_live.sh --course 0
docker run --rm -e RATE=50 osrr/watonomous__control:demo $D/run_live.sh --course 0 --cell 0.5
```

## Limitations / notes

- The simulator, the course, the obstacle size (4.5 x 2.0 m), the visibility range (40 m), the grid and the 50 m reference
  window are ours. The ego vehicle has the controller's own model, which is easier than CARLA. No sensor noise.
- Courses 1 to 9 shift the obstacles by up to 1 m along and 0.2 m across the road; the paper shows one course.
- "On the road" refers to the vehicle centre, as in the paper. The body crossed the bound by up to 1.15 m in completed runs.
- Longitudinal jerk was not compared. The moving-car case is not the paper's method, since the prediction is not released.
- The host was busy (load 8 to 55), so real-time results and solve times are only indicative.
- The run logs named here are not in the repository.

## Reviewer note (main session, 2026-12-23)

- Result `partial` confirmed: the released controller ran, but on a road, cars and vehicle simulated by us. The paper has no result tables, and its CARLA scenarios are not released.
- The verdicts were counted again from the run log: 8 of 10 courses completed (6 leaves the road, 8 touches a car), 10 of 10 off the road without the boundary, 0 of 10 completed without the exploration solver. The criterion was written at 06:54, before the first run. 8 of 10 is exactly our limit, and small changes of the set-up give 4 to 9.
- **The slow ellipse fit is not caused by our CPU limit.** `mvee()` with 576 points took 1.16 to 1.19 s with 2 CPUs, one thread, two fixed cores or no limit at all. The same formula without N x N matrices took 0.03 to 0.05 s with a difference below 1e-15, after the same 862 iterations. The library build of NumPy may matter; only the Ubuntu package was tested.
- Confirmed in `solver.py`: the obstacle constraint loop starts at k = 0, whose state is fixed to the measured one, so a car inside the enlarged ellipse gives a problem without a solution.
- The 13 contacts in real time depend on our 0.25 m grid, which the paper does not specify. They do not show that the authors' own system had this problem.
- Corrections made with the pull request: the repository has two commits, not one, and the first set of real-time runs had 14 valid runs with a 0.25 m grid, not 13 (all contacts). The 26 pairs of runs of the patch test were counted again from the logs: 0 completed with the released code, 8 with the patch. The branch was built from a fresh clone; the turn gives the same numbers and a real-time run hits a car, as before.
