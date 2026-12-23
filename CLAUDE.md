# CLAUDE.md

## What it is
Prototype code of Dempster, Al-Sharman, Rayside, Melek, "Real-Time Unified Trajectory Planning and Optimal
Control for Urban Autonomous Driving Under Static and Dynamic Obstacle Constraints" (ICRA 2023, arXiv
2209.09320): one nonlinear MPC that plans and controls, with road-boundary, obstacle and comfort constraints,
solved with CasADi/IPOPT, plus a second "exploration" solver that suggests new warm starts.
ROS 1 Noetic, Python 3. The CARLA scenarios, map, bridge and global planner are not in the repository.

## Architecture (`src/feedback/mpc`)
- `mpc_main.py` starts `controller.py: Controller`: odometry in, one solve every `opt.T` = 0.25 s, commands
  interpolated between the first two controls at 500 Hz (`mpc_output`, `feedback_desired_output`).
- `solver.py`: `Solver` (the NLP), `SolverContainer` (one NLP for each number of obstacles, 0 to 5),
  `ParallelSolver` (online solver plus exploration solver in another process).
- `occupancy.py: OccupancyCluster`: occupancy grid -> region growing -> minimum-volume ellipses.
- `spline.py: SplineFinder` (node `mpc_spline`): polylines of `/path_planning/ref_line` -> degree-9 polynomials.
- `config.yml`: weights, bounds, `boundary.strat` (side, halfplane, none), `parallel.active`.
- `src/ros_msgs`: message packages; `path_planning_msgs` needs `autoware_lanelet2_msgs` and `geographic_msgs`.

## Docker
- `docker/pp_local_planner/Dockerfile` (upstream) copies `src/path_planning/feedback`, which does not exist here.
- `docker/Dockerfile.demo` (ours) builds the catkin workspace and adds `docker/demo`.

```
docker build -f docker/Dockerfile.demo -t osrr/watonomous__control:demo .
docker run --rm --cpus=2 osrr/watonomous__control:demo
docker run --rm --cpus=2 osrr/watonomous__control:demo /ws/src/control_docker/demo/run_live.sh
```

- `docker/demo/course.py`: stand-in for CARLA (kinematic bicycle, course digitised from Fig. 3, metrics).
- `docker/demo/closed_loop.py`: upstream classes in lockstep, with the two ablations of the paper and the
  pass criterion; `--only dynamic` runs the moving-car case of Fig. 6 (exploratory).
- `docker/demo/live_sim.py`: the same simulator as a ROS node for the upstream `mpc.launch`, in real time.
