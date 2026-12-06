# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Overview

DVI Mapping System (Hamesse et al., IEEE RA-L 2024, DOI 10.1109/LRA.2024.3487496): dense indoor 3D
odometry/mapping for depth-visual-inertial sensors (time-of-flight camera + RGB + IMU, e.g. Azure Kinect).
An error-state iterated Kalman filter (ESIKF) propagates with the IMU, then corrects first with the
relative pose from a visual-inertial odometry (VINS-Mono, modified) and then with depth scan-to-map
registration against a probabilistic adaptive voxel map (VoxelMap / point-to-plane).
ROS 1 Noetic catkin workspace, C++ only, no tests.

## Architecture (catkin packages in the repo root)

- `camera_model/` - camera models + calibration (from VINS-Mono, Ceres).
- `feature_tracker/` - KLT feature tracker on `image_topic` -> `/feature_tracker/feature`.
- `vins_estimator/` - VINS-Mono sliding-window estimator; adds `/vins_estimator/pose_cov_stamped`
  (`PoseWithCovarianceStamped`, IMU pose in VINS world, covariance scaled by feature count; see
  `src/utility/visualization.cpp: pubPoseWithCovarianceStamped`).
- `pose_graph/` - VINS-Mono loop closure (not used by `k4a.launch`).
- `dvi_ms/` - the paper's fusion node (binary `dvi_ms`, node name from `ros::init` is `vilain`):
  - `src/main.cpp`: subscribes `imu_topic`, `lidar_topic` (depth cloud, fields x,y,z,rgb - see
    `include/lidar_processing.h` `l515_ros::Point`) and an ApproximateTime sync of cloud + VINS pose
    (max 0.1 ms apart, so cloud and image stamps must be identical). Before VINS is initialised it runs
    depth-inertial only (IMU propagation + scan-to-map); afterwards VIO relative-pose correction
    (`src/vio_processing.cpp`) followed by scan-to-map ESIKF (`correct_lidar`, voxel map in
    `include/voxel_mapping.h`).
  - IMU init (`src/imu_processing.cpp`) averages the first 200 IMU samples assuming the sensor is static;
    world frame = initial IMU frame.
  - Publishes `/vilain_odometry` (nav_msgs/Odometry), `/vilain_cloud`, `/vilain_cloud_downsampled_current`, `/planes`.
- `config/azure-kinect.yaml` - the only DVI config (Azure Kinect, 1280x720). Keys `R_D_to_IMU`/`t_D_to_IMU`
  (depth->IMU), `extrinsicRotation/Translation` (RGB->IMU, VINS), and the `vilain:` block
  (`imu_state_propagation`, `vio_state_correction`, `scan_to_map_state_correction`, voxel-map parameters).
- `dvi_ms/launch/k4a.launch` - JPEG republish + feature_tracker + vins_estimator + dvi_ms + rviz.

## Build / run (native)

```bash
# deps: ROS Noetic (desktop-full), libceres-dev (1.14), ros-noetic-librealsense2 (dvi_ms find_package(realsense2 REQUIRED))
cd ~/catkin_ws && catkin_make dvi_ms_generate_messages_cpp && catkin_make -j3
roslaunch dvi_ms k4a.launch      # then: rosbag play <bunker_dvi_sequence>.bag
```

`dvi_ms/CMakeLists.txt` misses `add_dependencies` on its message headers, so a plain parallel
`catkin_make` fails with `dvi_ms/Pose6D.h: No such file` - generate the messages first.

## Docker (replication)

Files added for the replication (upstream files untouched):

- `Dockerfile` - `osrf/ros:noetic-desktop-full` + Ceres + librealsense2, catkin build, default CMD runs the demo.
- `docker/run_demo.sh` - generates a synthetic bag, runs `docker/k4a_headless.launch` (k4a.launch without rviz)
  with `docker/synthetic_k4a.yaml`, plays the bag, records odometry, runs `docker/evaluate.py`
  (ATE after SE3 alignment) and prints `[demo] RESULT: PASS|FAIL`. `MODE=di` disables the VIO correction
  (depth-inertial ablation), `DURATION`, `RATE` env vars.
- `docker/make_synthetic_bag.py` - ray-cast textured 8x6x3 m room, IMU 200 Hz, JPEG RGB 15 Hz 640x360,
  coloured depth cloud 15 Hz, Azure Kinect extrinsics, ground truth npz.
- `docker/synthetic_k4a.yaml` - copy of `config/azure-kinect.yaml` with half-resolution intrinsics,
  fixed extrinsics, no time offset / rolling shutter, output paths in /tmp.

```bash
docker build --progress=plain -t osrr/charleshamesse__dvi-mapping-system:demo .
docker run --rm --name osrr_dvims -e ROS_DOMAIN_ID=185 osrr/charleshamesse__dvi-mapping-system:demo
docker run --rm --name osrr_dvims -e MODE=di osrr/charleshamesse__dvi-mapping-system:demo   # no VIO
```

ROS master runs on port 11485 inside the container. The Bunker DVI dataset share
(https://cloud.cylab.be/s/7PgyjbM2CBcakN5) returned "Share not found" in Dec 2026, hence the synthetic data.
