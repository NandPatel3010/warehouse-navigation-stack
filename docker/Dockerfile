FROM osrf/ros:jazzy-desktop

RUN apt-get update && apt-get install -y --no-install-recommends \
    build-essential \
    clang-format-18 \
    clang-tidy-18 \
    cmake \
    git \
    libegl-mesa0 \
    libgl1-mesa-dri \
    python3-colcon-common-extensions \
    python3-matplotlib \
    python3-rosdep \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /workspace
COPY src/ src/
RUN apt-get update \
    && if [ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]; then rosdep init; fi \
    && rosdep update --rosdistro jazzy \
    && rosdep install --from-paths src --ignore-src --rosdistro jazzy -y \
    && rm -rf /var/lib/apt/lists/*
COPY . .
