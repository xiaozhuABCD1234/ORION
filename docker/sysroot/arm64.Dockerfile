# ORION arm64 sysroot (Ubuntu 24.04 + ROS 2 Jazzy).
#
# Build on an x86_64 host with buildx + qemu:
#   docker/sysroot/export.sh
#
# The exported rootfs is consumed by the cross toolchain
# (bazel/toolchains/orion_clang_common) and by third_party/ros/jazzy_repo.bzl.
# Keep this list in sync with deploy/bootstrap/packages.txt (M5).

FROM --platform=linux/arm64 ubuntu:24.04

ENV DEBIAN_FRONTEND=noninteractive \
    LANG=C.UTF-8 \
    LC_ALL=C.UTF-8

RUN apt-get update && apt-get install -y --no-install-recommends \
      ca-certificates \
      curl \
      gnupg \
      lsb-release \
      software-properties-common \
    && add-apt-repository -y universe \
    && rm -rf /var/lib/apt/lists/*

# ROS 2 apt repository (Jazzy on Ubuntu 24.04 "noble").
RUN curl -fsSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
      -o /usr/share/keyrings/ros-archive-keyring.gpg \
    && echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu $(. /etc/os-release && echo ${UBUNTU_CODENAME}) main" \
      > /etc/apt/sources.list.d/ros2.list

RUN apt-get update && apt-get install -y --no-install-recommends \
      build-essential \
      libc6-dev \
      libstdc++-13-dev \
      libgcc-13-dev \
      ros-jazzy-ros-base \
      ros-jazzy-nav2-core \
      ros-jazzy-nav2-costmap-2d \
      ros-jazzy-nav2-util \
      ros-jazzy-nav2-theta-star-planner \
      ros-jazzy-nav2-mppi-controller \
      ros-jazzy-nav2-lifecycle-manager \
      ros-jazzy-nav2-map-server \
      ros-jazzy-nav2-planner \
      ros-jazzy-nav2-controller \
      ros-jazzy-nav2-bt-navigator \
      ros-jazzy-nav2-behavior-tree \
      ros-jazzy-nav2-waypoint-follower \
      ros-jazzy-nav2-velocity-smoother \
      ros-jazzy-nav2-collision-monitor \
      ros-jazzy-tf2-ros \
      ros-jazzy-tf2-eigen \
      ros-jazzy-tf2-geometry-msgs \
      ros-jazzy-message-filters \
      ros-jazzy-pcl-conversions \
      ros-jazzy-cv-bridge \
      ros-jazzy-image-transport \
      ros-jazzy-rosbag2 \
      ros-jazzy-rosbag2-cpp \
      ros-jazzy-rosbag2-storage \
      ros-jazzy-rosbag2-storage-sqlite3 \
      ros-jazzy-rosbag2-compression-zstd \
      ros-jazzy-foxglove-bridge \
      ros-jazzy-robot-state-publisher \
      ros-jazzy-joint-state-publisher \
      ros-jazzy-xacro \
      ros-jazzy-rviz2 \
      ros-jazzy-rmw-fastrtps-cpp \
      ros-jazzy-small-gicp-vendor \
      libeigen3-dev \
      libpcl-dev \
      libopencv-dev \
      libgtsam-dev \
      libceres-dev \
      liboctomap-dev \
      libboost-all-dev \
      libssl-dev \
      libzip-dev \
      nlohmann-json3-dev \
      libyaml-cpp-dev \
      libpng-dev \
      zlib1g-dev \
      libgoogle-glog-dev \
      libsuitesparse-dev \
      libtbb-dev \
      libfmt-dev \
      libspdlog-dev \
      libsqlite3-dev \
      libusb-1.0-0-dev \
      libudev-dev \
      python3 \
      python3-dev \
      python3-numpy \
      python3-yaml \
      python3-scipy \
    && rm -rf /var/lib/apt/lists/* /var/cache/apt/archives/*

# Trim documentation and package caches; the sysroot only needs headers,
# libraries and ROS metadata.
RUN rm -rf /usr/share/doc/* /usr/share/man/* /usr/share/info/* || true

ENV ROS_DISTRO=jazzy
