FROM osrf/ros:jazzy-desktop-full

ENV DEBIAN_FRONTEND=noninteractive

RUN apt-get update && apt-get install -y \
    bash-completion \
    git \
    sudo \
    x11-apps \
    mesa-utils \
    python3-flask \
    python3-flask-socketio \
    python3-eventlet \
    python3-psutil \
    python3-lxml \
    libboost-dev \
    libboost-system-dev \
    nlohmann-json3-dev \
    libsqlite3-dev \
    ros-jazzy-ros-gz \
    ros-jazzy-navigation2 \
    ros-jazzy-nav2-bringup \
    ros-jazzy-slam-toolbox \
    ros-jazzy-robot-localization \
    ros-jazzy-cartographer-ros \
    ros-jazzy-twist-mux \
    && rm -rf /var/lib/apt/lists/*

# Pre-install workspace dependencies using rosdep
WORKDIR /root/hbot_ws
COPY src ./src
RUN apt-get update && \
    rosdep update && \
    rosdep install --from-paths src --ignore-src -y --rosdistro jazzy && \
    rm -rf src && \
    rm -rf /var/lib/apt/lists/*