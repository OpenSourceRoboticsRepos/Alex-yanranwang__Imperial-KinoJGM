#!/bin/bash
# Headless KinoJGM demo. Part 1: trajectory generation (upstream KINOSolver/KinodynamicAstar/OccMap)
# on three synthetic obstacle scenes. Part 2: smoke test of the upstream resilient_planner_node
# FSM with fake odometry and a goal.
source /opt/ros/melodic/setup.bash
source /ws/devel/setup.bash
export ROS_MASTER_URI=${ROS_MASTER_URI:-http://localhost:11369}
export ROS_HOSTNAME=localhost
LOG=/tmp/demo_logs; mkdir -p $LOG
PORT=$(echo "$ROS_MASTER_URI" | sed -E 's#.*:([0-9]+).*#\1#')

roscore -p "$PORT" > $LOG/roscore.log 2>&1 &
CORE=$!
for i in $(seq 1 30); do rostopic list >/dev/null 2>&1 && break; sleep 0.5; done

echo "[demo] ===== Part 1: KinoJGM trajectory generation on synthetic scenes ====="
timeout 120 roslaunch kinojgm_demo demo.launch 2>&1 | tee $LOG/part1.log | grep -E "^\[demo\]|^        |kino replan|search success|Can't find"
P1=FAIL; grep -q "\[demo\] RESULT: PASS" $LOG/part1.log && P1=PASS
echo "[demo] Part 1: $P1"

echo "[demo] ===== Part 2: upstream resilient_planner_node FSM smoke test ====="
roslaunch resilient_planner rotors_sim.launch > $LOG/part2.log 2>&1 &
NODE=$!
sleep 4
rostopic pub -r 50 /hummingbird/ground_truth/odometry nav_msgs/Odometry \
  '{header: {frame_id: world}, pose: {pose: {position: {x: 0, y: 0, z: 1.2}, orientation: {w: 1.0}}}}' >/dev/null 2>&1 &
ODOM=$!
sleep 2
timeout 10 rostopic echo -n 1 /inityawstate > $LOG/inityaw.txt 2>&1 &
ECHO=$!
rostopic pub -1 /move_base_simple/goal geometry_msgs/PoseStamped \
  '{header: {frame_id: world}, pose: {position: {x: 6.0, y: 0.0, z: 1.2}, orientation: {w: 1.0}}}' >/dev/null 2>&1
wait $ECHO
sleep 1
kill $ODOM $NODE 2>/dev/null; wait $NODE 2>/dev/null
grep -E "KINOSolver\]Finish|from (INIT|WAIT_TARGET) to" $LOG/part2.log | sort | uniq -c | head
P2=FAIL
if grep -q "from WAIT_TARGET to INIT_YAW" $LOG/part2.log && grep -q "position" $LOG/inityaw.txt; then
  P2=PASS
  echo "[demo] /inityawstate received:"; sed -n '1,20p' $LOG/inityaw.txt | grep -A3 "position"
fi
echo "[demo] Part 2: $P2 (node initialised, accepted odometry + goal, FSM -> INIT_YAW, published /inityawstate for the external tracker)"

kill $CORE 2>/dev/null; wait 2>/dev/null
if [ "$P1" = PASS ] && [ "$P2" = PASS ]; then echo "[demo] RESULT: PASS"; exit 0; else echo "[demo] RESULT: FAIL"; exit 1; fi
