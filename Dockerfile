# DVI Mapping System (RA-L 2024) - ROS Noetic replication image (CPU only)
#
# Build:
#   docker build --progress=plain -t osrr/charleshamesse__dvi-mapping-system:demo .
# Run the headless synthetic demo (generates a synthetic Azure-Kinect-like bag:
# IMU 200 Hz + compressed RGB 15 Hz + coloured depth cloud 15 Hz of a textured
# room, plays it through feature_tracker + vins_estimator + dvi_ms, compares
# /vilain_odometry against ground truth, prints "[demo] RESULT: PASS|FAIL"):
#   docker run --rm --name osrr_dvims -e ROS_DOMAIN_ID=185 \
#       osrr/charleshamesse__dvi-mapping-system:demo
# Run on a real bag (Bunker DVI dataset, Azure Kinect topics /k4a/...):
#   docker run --rm -it -v /path/to/bags:/data osrr/charleshamesse__dvi-mapping-system:demo bash -c \
#     "roscore -p 11485 & sleep 3; roslaunch /catkin_ws/src/dvi-mapping-system/docker/k4a_headless.launch \
#        config_path:=/catkin_ws/src/dvi-mapping-system/config/azure-kinect.yaml & sleep 5; rosbag play /data/seq.bag"
FROM osrf/ros:noetic-desktop-full

ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
        libceres-dev libgoogle-glog-dev ros-noetic-librealsense2 \
        python3-catkin-tools python3-numpy python3-opencv python3-scipy \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /catkin_ws
# upstream packages only (docker/ is copied later so editing it does not trigger a rebuild)
COPY camera_model    /catkin_ws/src/dvi-mapping-system/camera_model
COPY config          /catkin_ws/src/dvi-mapping-system/config
COPY dvi_ms          /catkin_ws/src/dvi-mapping-system/dvi_ms
COPY feature_tracker /catkin_ws/src/dvi-mapping-system/feature_tracker
COPY pose_graph      /catkin_ws/src/dvi-mapping-system/pose_graph
COPY vins_estimator  /catkin_ws/src/dvi-mapping-system/vins_estimator

ARG JOBS=3
# dvi_ms/CMakeLists.txt lacks add_dependencies(dvi_ms ${catkin_EXPORTED_TARGETS}) for its own
# messages, so generate them first (otherwise "dvi_ms/Pose6D.h: No such file" in parallel builds)
RUN . /opt/ros/noetic/setup.sh && \
    catkin_make -DCMAKE_BUILD_TYPE=Release dvi_ms_generate_messages_cpp && \
    catkin_make -DCMAKE_BUILD_TYPE=Release -j${JOBS} 2>&1 | tail -n 80 && \
    test -x devel/lib/dvi_ms/dvi_ms && test -x devel/lib/vins_estimator/vins_estimator \
    && test -x devel/lib/feature_tracker/feature_tracker

COPY docker /catkin_ws/src/dvi-mapping-system/docker
ENV ROS_MASTER_URI=http://localhost:11485
RUN cp src/dvi-mapping-system/docker/entrypoint.sh /entrypoint.sh && \
    chmod +x /entrypoint.sh src/dvi-mapping-system/docker/*.sh src/dvi-mapping-system/docker/*.py
ENTRYPOINT ["/entrypoint.sh"]
CMD ["/catkin_ws/src/dvi-mapping-system/docker/run_demo.sh"]
