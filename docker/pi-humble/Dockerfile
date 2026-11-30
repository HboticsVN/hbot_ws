FROM --platform=linux/arm64 ros:humble-ros-base

ENV DEBIAN_FRONTEND=noninteractive

# Minimal dependencies required to cross-compile hbot_web (C++17) for
# Raspberry Pi running Ubuntu 22.04 + ROS 2 Humble.
RUN apt-get update && apt-get install -y \
    bash-completion \
    build-essential \
    cmake \
    pkg-config \
    libboost-dev \
    libboost-system-dev \
    nlohmann-json3-dev \
    libsqlite3-dev \
    ros-humble-rclcpp \
    ros-humble-ament-index-cpp \
    ros-humble-geometry-msgs \
    ros-humble-nav-msgs \
    ros-humble-sensor-msgs \
    ros-humble-std-msgs \
    ros-humble-tf2 \
    ros-humble-tf2-ros \
    ros-humble-ament-cmake-gtest \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /root/hbot_ws
