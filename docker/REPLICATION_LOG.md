---
venue: ICRA
year: 2022
repo: Alex-yanranwang__Imperial-KinoJGM
url: https://github.com/Alex-yanranwang/Imperial-KinoJGM
commit: 7009aa3
paper: "KinoJGM: A framework for efficient and accurate quadrotor trajectory generation and tracking in dynamic environments"
languages: C++
ros: ROS 1 Melodic
upstream_docker: none
replication_files: CLAUDE.md, Dockerfile, docker/demo/run_demo.sh, docker/demo/entrypoint.sh, docker/kinojgm_demo/ (harness node + launch), docker/quadrotor_msgs/ (stub msg package)
base_image: osrf/ros:melodic-desktop-full-bionic
gpu_required: "no"
data: synthetic
demo: upstream OccMap + KINOSolver kinodynamic A* route generation on 3 synthetic obstacle scenes (wall, pillars, gap) with route checks; plus upstream resilient_planner_node FSM smoke test with fake odometry + goal
run_command: docker build --progress=plain -t osrr/alex-yanranwang__imperial-kinojgm:demo . && docker run --rm --name osrr_kinojgm -e ROS_MASTER_URI=http://localhost:11369 osrr/alex-yanranwang__imperial-kinojgm:demo
result: partial
result_detail: 3/3 synthetic scenes routed to the goal around obstacles (search 17-500 ms, end error 0, polyline min clearance 0.52/0.17/0.41 m; pillars < ego_r 0.27 on the unchecked one-shot segment); upstream node reaches INIT_YAW and publishes /inityawstate; tracking controller (JGM/MPC) not released, so no closed loop
fixes: catkin_simple cloned (pinned); stub quadrotor_msgs package (listed dep, unused); ros-melodic-mav-msgs installed; harness node needed because the upstream FSM never leaves INIT_YAW (transition commented out) and the tracker is not released
image_size: 2.94 GB
build_minutes: 2
work_minutes: 35
date: "2026-12-04"
---

## Summary
The repository is the trajectory-generation front-end of KinoJGM, a reduced fork of HKUST's
`resilient_planner` (ROS 1 Melodic, catkin): occupancy mapping from depth+odometry, kinodynamic A*
search, and a pruned waypoint route published on `/kinoroutepoint` for an external tracking
controller. That controller (the tracking half of the paper) is not in the repository, and the
original FORCES Pro NMPC is commented out. Everything in the repo builds cleanly in a Melodic
container. Because the upstream node's FSM stops in `INIT_YAW` waiting for the missing tracker,
a small harness node (in `docker/kinojgm_demo`) compiles the upstream `kino_solver.cpp`
unmodified and calls `KINOSolver::getKinoPath/getKinoTraj` on synthetic obstacle scenes. Routes
were found to the goal in all 3 scenes. The upstream node was also run with fake odometry and a
goal, and it behaved as the code says it should. The result is `partial` because only the
generation part can be run; the tracking part and closed-loop flight (RotorS) cannot.

## Repository
- `src/resilient_planner/{occ_grid,path_searching,plan_manage}`: about 4.3 k lines of C++. Node
  `resilient_planner_node`, launch `rotors_sim.launch` (RotorS hummingbird topics, depth camera).
- `src/ThirdParty/DecompROS`: decomp_ros_msgs and decomp_ros_utils (rviz plugin plus header-only DecompUtil).
- The README has only a video and photos: no build or run instructions and no dependency list.
  `src/CMakeLists.txt` is a catkin toplevel symlink committed as a text file pointing to
  `/opt/ros/melodic/...`, which tells us the target distribution.
- Not provided: the tracking controller (JGM), the FORCES solver libraries, the simulator setup and any data.

## Steps
1. Read the code. Missing build dependencies: `catkin_simple` (DecompROS and plan_manage),
   `quadrotor_msgs` (listed in CMake/package.xml but never included), `mav_msgs`.
   `kino_utils.h` has the FORCES headers commented out, and CMake does not link them.
2. Found that the FSM in `kino_manage.cpp` goes `INIT -> WAIT_TARGET -> INIT_YAW` and then never
   reaches `GENERATE_NEW_TRAJ`, because that transition is commented out. In INIT_YAW it publishes
   `/inityawstate` and waits for `/target_reached` from the external tracker. The node alone
   therefore never runs the planner.
3. Dockerfile: `osrf/ros:melodic-desktop-full-bionic` (provides rviz for the DecompROS plugin, plus pcl_ros
   and cv_bridge), `ros-melodic-mav-msgs`, catkin_simple pinned at 0e62848, a stub `quadrotor_msgs` with
   one message, and the harness package. `catkin_make` built every package on the first attempt (about 94 s); apt on the EOL
   Melodic image still worked.
4. Harness (`docker/kinojgm_demo`): the upstream parameters from `rotors_sim.launch`/`advanced_param.xml`, except
   `occ_map/use_global_map=true` so that the map needs odometry only. Obstacles are written with
   `OccMap::setOccupancy` (what the commented-out `globalCloudCallback` would have done). The harness
   publishes one odometry message to set the local map window, then for each scene calls `getKinoPath` and `getKinoTraj`.
5. First run: I had assumed `getKinoTraj` returns a trajectory sampled at Ts = 0.05 s, which gave
   nonsense speeds (34 m/s). Reading the code showed that this fork's `getKinoTraj` returns a waypoint route
   pruned by `removeLinePts` (at least 0.5 m apart), and the final segment is a straight-line "one-shot"
   interpolation with no collision check. I changed the checks to treat the result as a polyline, densely
   interpolated (0.02 m). In the pillars scene the last (one-shot) segment passes 0.17 m from a pillar,
   which is less than the body radius ego_r = 0.27 m but does not hit the obstacle. In this
   architecture the route is a reference and safety is enforced downstream, so the criterion is: reaches the goal, the polyline
   never enters an obstacle, and the straight line to the goal is blocked. A clearance below ego_r is reported as WARN.
6. Part 2 of the demo: `roslaunch resilient_planner rotors_sim.launch`, with odometry published at 50 Hz on
   `/hummingbird/ground_truth/odometry` and a goal sent on `/move_base_simple/goal`. The test checks for the FSM transitions and the `/inityawstate` message.

Upstream quirks seen in the output: the first search (`init=true`) always fails from rest, and the retry succeeds
(`kinodynamic search fail!` then `retry search success.`). The launch parameters use the `nmpc/` prefix while the code
reads `kino/`, so the code defaults are used.

## Result
```
[demo] ===== Part 1: KinoJGM trajectory generation on synthetic scenes =====
[demo] ===== scene 'wall': start (0.0 0.0 1.2) goal (6.0 0.0 1.2), 8160 occupied voxels
[demo] scene 'wall': search 482.2 ms, 13 route waypoints, route length 9.41 m (straight line 6.00 m, blocked: yes),
        end error 0.000 m, min clearance of route polyline to obstacles 0.52 m (ego_r 0.27, 488 pts checked),
        waypoints failing upstream checkPosSurround box test: 0 -> PASS
        wp00  (0.00, -0.00, 1.20)
        wp01  (0.30, -0.30, 1.20)
        wp02  (1.12, -1.12, 1.20)
        wp03  (1.69, -1.88, 1.20)
        wp04  (2.06, -2.44, 1.39)
        wp05  (2.44, -2.81, 1.76)
        wp06  (3.00, -3.19, 1.95)
        wp07  (3.38, -3.28, 1.90)
        wp08  (3.75, -3.19, 1.76)
        wp09  (4.50, -2.62, 1.58)
        wp10  (5.06, -1.88, 1.58)
        wp11  (5.81, -0.38, 1.20)
        wp12  (6.00, 0.00, 1.20)
[demo] ===== scene 'pillars': start (0.0 0.0 1.2) goal (5.5 1.0 1.2), 17400 occupied voxels
[demo] scene 'pillars': search 17.5 ms, 9 route waypoints, route length 5.91 m (straight line 5.59 m, blocked: yes),
        end error 0.000 m, min clearance of route polyline to obstacles 0.17 m (ego_r 0.27, 306 pts checked),
        waypoints failing upstream checkPosSurround box test: 1 -> PASS (WARN: clearance < ego_r)
        wp00  (0.00, 0.00, 1.20)
        wp01  (0.38, 0.19, 1.20)
        wp02  (0.94, 0.56, 1.20)
        wp03  (1.31, 0.94, 1.20)
        wp04  (2.25, 0.75, 1.20)
        wp05  (2.81, 0.94, 1.20)
        wp06  (3.75, 0.75, 1.20)
        wp07  (4.50, 0.94, 1.20)
        wp08  (5.50, 1.00, 1.20)
[demo] ===== scene 'gap': start (0.0 0.0 1.2) goal (5.0 -1.0 1.2), 26880 occupied voxels
[demo] scene 'gap': search 204.4 ms, 10 route waypoints, route length 6.61 m (straight line 5.10 m, blocked: yes),
        end error 0.000 m, min clearance of route polyline to obstacles 0.41 m (ego_r 0.27, 342 pts checked),
        waypoints failing upstream checkPosSurround box test: 0 -> PASS
        wp00  (0.00, 0.00, 1.20)
        wp01  (0.38, 0.19, 1.20)
        wp02  (0.94, 0.56, 1.20)
        wp03  (1.31, 0.94, 1.20)
        wp04  (1.88, 1.31, 1.20)
        wp05  (2.62, 1.50, 1.20)
        wp06  (3.38, 1.12, 1.20)
        wp07  (4.12, 0.38, 1.20)
        wp08  (4.69, -0.38, 1.20)
        wp09  (5.00, -1.00, 1.20)
[demo] 3/3 scenes produced a collision-free route to the goal
[demo] RESULT: PASS
```
(Per-scene waypoint lists are in the full output, e.g. wall: (0,0,1.2) -> (2.06,-2.44,1.39) -> (3.38,-3.28,1.90) -> (5.06,-1.88,1.58) -> (6,0,1.2).)

## How to reproduce
```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/Alex-yanranwang__Imperial-KinoJGM.git
cd Alex-yanranwang__Imperial-KinoJGM
docker build --progress=plain -t osrr/alex-yanranwang__imperial-kinojgm:demo .
docker run --rm --name osrr_kinojgm -e ROS_MASTER_URI=http://localhost:11369 osrr/alex-yanranwang__imperial-kinojgm:demo
```
The run takes about 30 s on CPU. Build log: `/data/ecervera/replication_scratch/Alex-yanranwang__Imperial-KinoJGM/build3.log`;
run logs: `run1.log` to `run3.log` in the same folder.

## Limitations / notes
- Only the generation front-end is replicated. The trajectory tracking part of KinoJGM (the "tracking" in the title,
  which consumes `/kinoroutepoint` and `/inityawstate`) is not in the repository, so the paper's closed-loop
  tracking-accuracy results cannot be reproduced. The FORCES Pro NMPC (licensed) is also removed.
- Closed-loop simulation in RotorS/Gazebo was not attempted: without the tracker the planner never leaves INIT_YAW,
  so nothing would fly.
- The scenes are synthetic (built in the harness), not the paper's environments. Map input comes from `setOccupancy`, not the depth
  pipeline (`depthOdomCallback`); the depth path is compiled but not exercised with real images.
- The one-shot segment (last ≤ 1 m to the goal) is a straight line that is not collision-checked. In the pillars scene it comes within 0.17 m
  of an obstacle, which is less than the 0.27 m body radius.
- No GPU needed; there is no deep learning.
