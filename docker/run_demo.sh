#!/bin/bash
# Headless synthetic demo of the DVI mapping system:
#  1. generate a synthetic DVI bag (textured room, IMU + RGB + depth cloud) with ground truth
#  2. roscore + feature_tracker + vins_estimator + dvi_ms (docker/k4a_headless.launch)
#  3. play the bag (RATE, default 0.5x) and record /vilain_odometry and /vins_estimator/odometry
#  4. compute ATE vs ground truth and print [demo] RESULT: PASS|FAIL
# Env: MODE=dvi (default: IMU propagation + VIO + depth scan-to-map) | di (depth-inertial only, VIO off)
#      DURATION (s, default 40), RATE (default 0.5)
set -u
D=/catkin_ws/src/dvi-mapping-system/docker
W=/tmp/demo; mkdir -p $W /tmp/vins_output /tmp/vins_pose_graph
MODE=${MODE:-dvi}; DURATION=${DURATION:-40}; RATE=${RATE:-0.5}
PORT=${ROS_PORT:-11485}
export ROS_MASTER_URI=http://localhost:$PORT
CFG=$W/config.yaml
cp $D/synthetic_k4a.yaml $CFG
if [ "$MODE" = "di" ]; then sed -i 's/vio_state_correction: 1/vio_state_correction: 0/' $CFG; fi
echo "[demo] mode=$MODE duration=${DURATION}s rate=${RATE}x master=$ROS_MASTER_URI"

python3 $D/make_synthetic_bag.py ${GEN_ARGS:-} --out $W/synthetic.bag --gt $W/gt.npz --duration $DURATION || { echo "[demo] RESULT: FAIL (bag generation)"; exit 1; }

roscore -p $PORT > $W/roscore.log 2>&1 &
for i in $(seq 1 30); do rosparam list >/dev/null 2>&1 && break; sleep 1; done
rosparam set use_sim_time true
roslaunch $D/k4a_headless.launch config_path:=$CFG > $W/launch.log 2>&1 &
sleep 6
rosbag record -O $W/odom.bag /vilain_odometry /vins_estimator/odometry __name:=odom_recorder > $W/record.log 2>&1 &
sleep 2
T0=$(date +%s)
rosbag play --clock -r $RATE -q $W/synthetic.bag
sleep 5
echo "[demo] bag played in $(( $(date +%s) - T0 )) s wall time"
rosnode kill /odom_recorder >/dev/null 2>&1; sleep 2
grep -c "\[correction-stm\]  successful" ~/.ros/log/latest/dvi_ms*.log 2>/dev/null | sed 's/^/[demo] dvi_ms scan-to-map corrections: /'
grep -c "\[correction-vio\] will propagate state with VIO" ~/.ros/log/latest/dvi_ms*.log 2>/dev/null | sed 's/^/[demo] dvi_ms VIO corrections: /'
grep -m1 "Initialization finish" ~/.ros/log/latest/vins_estimator*.log 2>/dev/null | sed 's/^/[demo] vins: /'
rosnode kill -a >/dev/null 2>&1; sleep 1; kill %1 2>/dev/null
mkdir -p $W/ros_logs && cp ~/.ros/log/latest/*.log $W/ros_logs/ 2>/dev/null
python3 $D/evaluate.py --bag $W/odom.bag --gt $W/gt.npz
