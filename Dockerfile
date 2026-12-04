# KinoJGM (ICRA 2022) - quadrotor kinodynamic trajectory generation (resilient_planner fork), ROS 1 Melodic.
#
# Build:
#   docker build --progress=plain -t osrr/alex-yanranwang__imperial-kinojgm:demo .
#
# Headless demo (default CMD, ~30 s, CPU only):
#   docker run --rm --name osrr_kinojgm -e ROS_MASTER_URI=http://localhost:11369 \
#       osrr/alex-yanranwang__imperial-kinojgm:demo
#   Part 1 runs the upstream KINOSolver / KinodynamicAstar / OccMap code (via docker/kinojgm_demo)
#   on three synthetic obstacle scenes (wall, pillars, gap) and checks the trajectories
#   (collision-free, reaches goal, velocity limit). Part 2 starts the upstream resilient_planner_node
#   (rotors_sim.launch) with fake odometry + a goal and checks that its FSM reaches INIT_YAW and
#   publishes /inityawstate. Ends with "[demo] RESULT: PASS|FAIL".
#
# Upstream node only (expects RotorS odometry/depth topics and an external tracking controller):
#   docker run --rm -it --name osrr_kinojgm osrr/alex-yanranwang__imperial-kinojgm:demo \
#       roslaunch resilient_planner rotors_sim.launch
FROM osrf/ros:melodic-desktop-full-bionic

ENV DEBIAN_FRONTEND=noninteractive

RUN apt-get update && apt-get install -y --no-install-recommends \
        ros-melodic-mav-msgs git \
    && rm -rf /var/lib/apt/lists/*

# catkin_simple (needed by DecompROS and plan_manage), pinned
RUN mkdir -p /ws/src && cd /ws/src \
    && git clone https://github.com/catkin/catkin_simple.git \
    && cd catkin_simple && git checkout 0e62848b12da76c8cc58a1add42b4f894d1ac21e

# upstream sources (src/CMakeLists.txt in the repo is a dangling symlink stored as text; not copied)
COPY src/resilient_planner /ws/src/resilient_planner
COPY src/ThirdParty /ws/src/ThirdParty
# replication additions: quadrotor_msgs stand-in + headless harness
COPY docker/quadrotor_msgs /ws/src/quadrotor_msgs
COPY docker/kinojgm_demo /ws/src/kinojgm_demo

RUN . /opt/ros/melodic/setup.sh && cd /ws \
    && catkin_make -DCMAKE_BUILD_TYPE=Release -j"$(nproc)"

COPY docker/demo /demo
RUN chmod +x /demo/*.sh && echo "source /ws/devel/setup.bash" >> /root/.bashrc
WORKDIR /ws
ENTRYPOINT ["/demo/entrypoint.sh"]
CMD ["/demo/run_demo.sh"]
