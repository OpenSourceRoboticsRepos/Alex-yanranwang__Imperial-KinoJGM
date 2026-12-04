# CLAUDE.md

## What this is
Code release for the ICRA 2022 paper "KinoJGM: A framework for efficient and accurate quadrotor
trajectory generation and tracking in dynamic environments" (Imperial College). It is a fork of
HKUST's `resilient_planner` (Yuwei Wu et al.) reduced to the trajectory-generation front-end:
a ROS 1 (Melodic, catkin) node that builds a local occupancy map from a depth camera + odometry,
runs a kinodynamic A* search to a goal, prunes the result into a sparse waypoint route and
publishes it on `/kinoroutepoint` (`resilient_planner/kinoRoutePoint`: `trajectory` = flat xyz
list) for an **external tracking controller** that is not in this repository. The FORCES Pro NMPC
of the original resilient_planner is commented out (no solver libraries shipped).

## Layout
- `src/resilient_planner/occ_grid` - `OccMap`: probabilistic voxel map (depth+odom via message_filters, or
  `use_global_map` mode with odometry only); `checkPosSurround`, `checkState` collision checks.
- `src/resilient_planner/path_searching` - `KinodynamicAstar`: double-integrator A* (acc inputs, tau=max_tau),
  near-goal "one-shot" = straight-line interpolation (10 points, not collision-checked), `getKinoTraj`
  samples at Ts then `removeLinePts` prunes to waypoints >= 0.5 m apart.
- `src/resilient_planner/plan_manage` - package `resilient_planner`: `KINOManage` FSM (`kino_manage.cpp`),
  `KINOSolver` (`kino_solver.cpp`, wraps the A* and publishes MultiDOFJointTrajectory commands), node
  `resilient_planner_node`, launch `rotors_sim.launch` (+ `advanced_param.xml`) for RotorS hummingbird topics.
- `src/ThirdParty/DecompROS` - decomp_ros_msgs / decomp_ros_utils (header-only DecompUtil + rviz plugin).
- `src/CMakeLists.txt` is a catkin toplevel symlink committed as a plain text file (ignore it).

## Quirks
- FSM: `INIT -> WAIT_TARGET -> INIT_YAW`, then it stays in INIT_YAW (the transition to
  GENERATE_NEW_TRAJ is commented out); it publishes `/inityawstate` and waits for the external
  tracker (`/target_reached`). So the node alone never plans.
- Launch params use the `nmpc/` prefix but the code reads `kino/...` (defaults are used).
- The first search with `init=true` always fails from rest (only the zero start acceleration is
  expanded); the retry with `init=false` succeeds.
- Build deps not in the repo: `catkin_simple`, `quadrotor_msgs` (listed but unused), `mav_msgs`.

## Docker (replication)
- `Dockerfile` (FROM osrf/ros:melodic-desktop-full-bionic): adds ros-melodic-mav-msgs, catkin_simple
  (pinned), `docker/quadrotor_msgs` (stub), `docker/kinojgm_demo` (harness), catkin_make in `/ws`.
- `docker/kinojgm_demo`: node that compiles the upstream `kino_solver.cpp` unmodified and drives
  `OccMap` + `KINOSolver::getKinoPath/getKinoTraj` on three synthetic scenes (wall, pillars, gap),
  checking each route (reaches goal, polyline clearance to obstacles). Launch `demo.launch`.
- `docker/demo/run_demo.sh`: part 1 = harness; part 2 = upstream `rotors_sim.launch` with fake odometry
  and a goal, checks FSM reaches INIT_YAW and `/inityawstate` is published. Prints `[demo] RESULT: PASS|FAIL`.

```
docker build --progress=plain -t osrr/alex-yanranwang__imperial-kinojgm:demo .
docker run --rm --name osrr_kinojgm -e ROS_MASTER_URI=http://localhost:11369 osrr/alex-yanranwang__imperial-kinojgm:demo
```
CPU only; no GPU needed.
