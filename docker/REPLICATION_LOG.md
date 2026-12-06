---
venue: RAL
year: 2024
repo: charleshamesse__dvi-mapping-system
url: https://github.com/charleshamesse/dvi-mapping-system
commit: 414bef4
paper: Depth-Visual-Inertial (DVI) Mapping System for Robust Indoor 3D Reconstruction
languages: C++
ros: ROS 1 Noetic
upstream_docker: none
replication_files: CLAUDE.md, Dockerfile, docker/entrypoint.sh, docker/run_demo.sh, docker/make_synthetic_bag.py, docker/evaluate.py, docker/synthetic_k4a.yaml, docker/k4a_headless.launch
base_image: osrf/ros:noetic-desktop-full
gpu_required: "no"
data: "synthetic (generated in the container: 40 s textured-room DVI bag, IMU 200 Hz + JPEG RGB 15 Hz + depth cloud 15 Hz, ~150 MB; Bunker DVI dataset share is offline)"
demo: "synthetic Azure-Kinect-like bag played through feature_tracker + vins_estimator + dvi_ms (ESIKF: IMU propagation, VIO correction, depth scan-to-map), /vilain_odometry compared with ground truth (ATE)"
run_command: docker build --progress=plain -t osrr/charleshamesse__dvi-mapping-system:demo . && docker run --rm --name osrr_dvims -e ROS_DOMAIN_ID=185 osrr/charleshamesse__dvi-mapping-system:demo
result: partial
result_detail: "synthetic 40 s / 26 m trajectory: dvi_ms 600/600 poses, ATE RMSE 0.014 m (depth-inertial ablation 0.017 m), RESULT: PASS; but the VINS-Mono front-end diverges on the synthetic data (ATE 400 m), so the VIO branch is not validated, and no real data (dataset share dead)"
fixes: Bunker DVI dataset share returns "Share not found" -> synthetic data generator; dvi_ms CMakeLists misses message-generation dependency -> build dvi_ms_generate_messages_cpp first; scipy 1.3 lacks Rotation.as_matrix -> shim; headless launch without rviz; config copy with 640x360 intrinsics, no td/rolling shutter, /tmp output paths; ROS master on port 11485
image_size: 5.83 GB
build_minutes: 4
work_minutes: 75
date: "2026-12-06"
---

## Summary

The DVI Mapping System (ROS Noetic catkin workspace: modified VINS-Mono + the `dvi_ms` ESIKF fusion node
with a VoxelMap-style depth scan-to-map update) builds cleanly in a Noetic Docker image after one
build-order workaround. The paper's evaluation data (Bunker DVI dataset) is no longer downloadable
(Nextcloud share returns "Share not found"), so I wrote a generator for a synthetic Azure-Kinect-like
bag (ray-cast textured 8x6x3 m room, Azure Kinect extrinsics, IMU 200 Hz, compressed RGB and coloured
depth cloud at 15 Hz, ground truth). On it the full pipeline runs headless and `dvi_ms` tracks the
26 m, 40 s trajectory with 1.4 cm ATE RMSE (`[demo] RESULT: PASS`). However, the VINS-Mono front-end
diverges on the synthetic data in every variant I tried, so `dvi_ms` effectively runs as a
depth-inertial odometry (VIO-off ablation: 1.7 cm ATE). It still tolerates the bad VIO input, which
matches the paper's robustness claim, but the VIO correction branch was not shown to help. Result: `partial`.
CPU only. The GPU was not needed.

## Repository

- Packages: `camera_model`, `feature_tracker`, `vins_estimator`, `pose_graph` (VINS-Mono, slightly
  modified: `vins_estimator` also publishes `/vins_estimator/pose_cov_stamped` with a feature-count-scaled
  covariance), and `dvi_ms` (the paper's node: IMU propagation, VIO relative-pose ESIKF update, depth
  point-to-plane scan-to-map ESIKF update on an adaptive voxel map, degeneracy handling).
- Config: only `config/azure-kinect.yaml` (Azure Kinect at 1280x720). Launch: `dvi_ms/launch/k4a.launch` (includes rviz).
- No tests, no example data, no Dockerfile. README says to use the Bunker DVI dataset.

## Steps

1. Read the README, CMakeLists, `dvi_ms/src/main.cpp`, `vio_processing.cpp`, `lidar_processing.h` (cloud
   fields x,y,z,rgb), and `imu_processing.cpp` (static IMU init over 200 samples, world = initial IMU frame).
   Noted that cloud and VINS pose are synchronised with at most 0.1 ms between them, so cloud stamps must equal image stamps.
2. Data: the dataset page links to `https://cloud.cylab.be/s/7PgyjbM2CBcakN5`, which returns HTTP 404
   "Share not found - This share does not exist or is no longer available". There is no other mirror.
3. Dockerfile on `osrf/ros:noetic-desktop-full` + `libceres-dev` (1.14) + `ros-noetic-librealsense2`
   (`dvi_ms` does `find_package(realsense2 REQUIRED)`). First build:
   `dvi_ms/include/common_lib.h:12:10: fatal error: dvi_ms/Pose6D.h: No such file or directory`
   (missing `add_dependencies` for its own messages). Fix: `catkin_make dvi_ms_generate_messages_cpp`
   before `catkin_make -j3`. A `set -o pipefail` under `/bin/sh` broke one attempt (removed). Then the build
   succeeded in about 4 min (load average around 9).
4. Wrote `docker/make_synthetic_bag.py`. Its first run failed with `'Rotation' object has no attribute 'as_matrix'`
   (scipy 1.3 on focal), which an `as_dcm` shim fixed. I also wrote `docker/evaluate.py` (Umeyama SE3 alignment, ATE),
   `docker/run_demo.sh` (roscore on port 11485, headless launch, `rosbag play -r 0.5 --clock`, records odometry, evaluates), and
   `docker/synthetic_k4a.yaml` (a copy of the Azure config with half-resolution intrinsics, fixed extrinsics, no time
   offset or rolling shutter, and output paths in /tmp).
5. First demo run: dvi_ms ATE 0.021 m over 26 m, PASS. VINS-Mono initialised at t=4.06 s but then drifted to
   hundreds of metres. Its log shows `big IMU acc bias estimation 2.65` and `misalign visual structure with IMU`. VINS yaw
   followed the ground truth, but roll and pitch were off by 0.2-0.4 rad, which points to a bad gravity estimate.
6. Variants tried to make VINS converge: a shorter static period and ramp (1-2 s), extra high-frequency
   translational excitation (0.25 m), and a band-limited texture to avoid grazing-angle aliasing. VINS diverged in every
   variant. With the more aggressive motion, dvi_ms also degraded (ATE 0.24-0.32 m, FAIL). Kept the gentle motion
   (3 s static, 3 s ramp) with a blurred texture as the default. I checked the VINS fork code (extrinsic and IMU handling are
   stock VINS-Mono) but did not find the cause. It may be a property of the synthetic data rather than of the code.
7. Final runs with the rebuilt image: the default (full DVI) run and `MODE=di` (VIO correction off).

## Result

Default run (`docker run --rm ... :demo`, 124 s wall time, host load average about 5-7):

```
[gen] wrote /tmp/demo/synthetic.bag: 8001 IMU, 600 images, 600 clouds, trajectory length 26.0 m
[demo] bag played in 86 s wall time
[demo] dvi_ms scan-to-map corrections: 600
[demo] dvi_ms VIO corrections: 539
[demo] vins: [INFO] [..., 1004.068299833]: Initialization finish!
[eval] dvi_ms (/vilain_odometry)    poses= 600 (100% of frames, 39.9 s)  GT length=26.00 m  est length=26.06 m  ATE RMSE=0.014 m  max=0.033 m  final=0.016 m
[eval] VINS-Mono (/vins_estimator/odometry) poses= 541 (90% of frames, 36.0 s)  GT length=25.82 m  est length=1268.83 m  ATE RMSE=400.479 m  max=781.570 m  final=781.570 m
[demo] dvi_ms ATE RMSE 0.014 m over 26.0 m (thresholds: ATE <= 0.15 m, coverage >= 70%)
[demo] RESULT: PASS
```

Depth-inertial ablation (`-e MODE=di`): `dvi_ms ... ATE RMSE=0.017 m max=0.082 m`, `RESULT: PASS`.
The dvi_ms orientation matched the ground-truth relative rotation to about 0.01 rad over the whole run.

## How to reproduce

```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/charleshamesse__dvi-mapping-system.git
cd charleshamesse__dvi-mapping-system
docker build --progress=plain -t osrr/charleshamesse__dvi-mapping-system:demo .
docker run --rm --name osrr_dvims -e ROS_DOMAIN_ID=185 osrr/charleshamesse__dvi-mapping-system:demo
docker run --rm --name osrr_dvims -e MODE=di osrr/charleshamesse__dvi-mapping-system:demo        # VIO off
# options: -e DURATION=40 -e RATE=0.5 -e GEN_ARGS="--static 3 --ramp 3 --tex_blur 2.5 --exc 0"
# keep outputs (bag, gt.npz, odom.bag, ROS logs): -v $PWD/out:/tmp/demo
```

Build logs and run logs: `/data/ecervera/replication_scratch/charleshamesse__dvi-mapping-system/` (build4.log, final_dvi.log, final_di.log).

## Limitations / notes

- No real data: the Bunker DVI dataset (the paper's only evaluation data) is offline, so none of the paper's numbers were reproduced.
- The VINS-Mono front-end diverged on the synthetic data, so the paper's key contribution (VIO + depth fusion, and its
  benefit in visually or geometrically degenerate sequences) was not demonstrated. The ESIKF did keep accurate odometry
  despite the diverging VIO input. The 0.15 m outlier gate on VIO deltas and the tight scan-to-map update dominate.
- The synthetic room is an ideal box of 6 planes with a 5 mm depth noise model. It contains no degeneracies, dynamic objects or lighting changes.
- `dvi_ms` prints very verbose logs. The launch file sends node output to log files, which run_demo.sh copies to `/tmp/demo/ros_logs`.
- Image size 5.83 GB (desktop-full base). The GPU was down on the host, and none is needed.
