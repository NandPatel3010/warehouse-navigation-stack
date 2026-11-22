FROM osrf/ros:jazzy-desktop

RUN apt-get update && apt-get install -y --no-install-recommends \
    build-essential \
    clang-format-18 \
    clang-tidy-18 \
    cmake \
    python3-colcon-common-extensions \
    ros-jazzy-ament-cmake-gtest \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /workspace
COPY . .
