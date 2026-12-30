# Kinematic-ICP (ICRA 2025): build of the ROS 2 package and a short run on the authors' sample bag.
#
#   docker build -t kinematic-icp .
#   mkdir -p data results
#   docker run --rm --init --user "$(id -u):$(id -g)" \
#     -v "$PWD/data:/data" -v "$PWD/results:/results" kinematic-icp
#
# The first run downloads the sample bag (780 MB) from the authors' server. CPU only, no display.
# The authors' files are not changed in the image. With --build-arg APPLY_FIXES=1
# docker/suggested_fixes.patch is applied to the copy in the image.
FROM ros:jazzy-ros-base

RUN apt-get update \
    && apt-get install -y --no-install-recommends \
       ca-certificates curl libeigen3-dev libtbb-dev robin-map-dev python3-numpy \
       ros-jazzy-sophus ros-jazzy-laser-geometry ros-jazzy-visualization-msgs ros-jazzy-rosbag2-storage-mcap \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /ws
COPY cpp src/kinematic-icp/cpp
COPY ros src/kinematic-icp/ros
COPY docker/suggested_fixes.patch /opt/demo/
ARG APPLY_FIXES=0
RUN if [ "$APPLY_FIXES" = 1 ]; then git -C src/kinematic-icp apply /opt/demo/suggested_fixes.patch; fi
RUN . /opt/ros/jazzy/setup.sh \
    && MAKEFLAGS=-j2 CMAKE_BUILD_PARALLEL_LEVEL=2 colcon build --parallel-workers 1 --event-handlers console_direct+

COPY docker/check_timestamps src/check_timestamps
RUN . /opt/ros/jazzy/setup.sh \
    && cmake -S src/check_timestamps -B build/check_timestamps -DKINEMATIC_ICP_ROS_DIR=/ws/src/kinematic-icp/ros \
    && cmake --build build/check_timestamps -j2 \
    && cp build/check_timestamps/check_timestamps /usr/local/bin/

COPY docker/run_demo.sh docker/compare_poses.py /opt/demo/
RUN mkdir -p /data /results && chown ubuntu:ubuntu /data /results
ENV HOME=/tmp ROS_LOG_DIR=/tmp/ros_log PYTHONUNBUFFERED=1
USER ubuntu
CMD ["bash", "/opt/demo/run_demo.sh"]
