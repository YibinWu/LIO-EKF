# LIO-EKF (ICRA 2024) on ROS Noetic, headless demo on the complete M2DGR street_08 sequence.
#
#   docker build -t lioekf:demo .
#   python3 docker/fetch_data.py <data>        # 5.4 GB: all LiDAR + IMU messages, and the ground truth
#   docker run --rm --user "$(id -u):$(id -g)" -v <data>:/data:ro -v <out>:/out \
#       lioekf:demo                            # about 9 minutes (bag at real time)
#
# No GPU is needed. <out> gets the trajectory, the run time of every scan and the scores.
FROM ros:noetic-ros-core-focal

SHELL ["/bin/bash", "-o", "pipefail", "-c"]
ENV DEBIAN_FRONTEND=noninteractive

# libtbb-dev (TBB 2020) is part of ros-noetic-desktop(-full), but not of this small base image.
# Without it KISS-ICP builds oneTBB, which <execution> of GCC 9 cannot use.
RUN apt-get update \
 && apt-get install -y --no-install-recommends \
      build-essential ca-certificates curl git libtbb-dev patch python3-pip \
      ros-noetic-geometry-msgs ros-noetic-nav-msgs ros-noetic-rosbag \
      ros-noetic-sensor-msgs ros-noetic-tf ros-noetic-tf2-ros \
 && rm -rf /var/lib/apt/lists/*

# kiss-icp.cmake needs FetchContent with SOURCE_SUBDIR (CMake 3.18); Ubuntu 20.04 has 3.16.
RUN pip3 install --no-cache-dir cmake==3.24.3

# Eigen 3.4 is a prerequisite of the README; Ubuntu 20.04 has 3.3.7.
RUN curl -fsSL --retry 5 https://gitlab.com/libeigen/eigen/-/archive/3.4.0/eigen-3.4.0.tar.gz \
      | tar xz -C /opt \
 && cmake -S /opt/eigen-3.4.0 -B /opt/eigen-build -DBUILD_TESTING=OFF -DEIGEN_BUILD_DOC=OFF \
 && cmake --install /opt/eigen-build \
 && rm -rf /opt/eigen-3.4.0 /opt/eigen-build

# KISS-ICP provides the ATE and KITTI metrics cited by the paper (same version as the C++ core).
RUN pip3 install --no-cache-dir --no-deps numpy==1.24.4 kiss-icp==0.2.10

COPY . /catkin_ws/src/LIO-EKF
# The patch only adds a timer around the correction step, active when LIO_EKF_TIMING is set.
RUN patch -d /catkin_ws/src/LIO-EKF -p1 < /catkin_ws/src/LIO-EKF/docker/timing.patch \
 && source /opt/ros/noetic/setup.bash \
 && cd /catkin_ws \
 && catkin_make -j2 \
 && rm -rf /catkin_ws/build \
 && useradd --create-home demo

ENV DATA_DIR=/data OUT_DIR=/out HOME=/home/demo
RUN mkdir -p /out && chmod 777 /out /home/demo
USER demo
CMD ["bash", "/catkin_ws/src/LIO-EKF/docker/run_demo.sh"]
