FROM ros:humble-ros-base-jammy@sha256:c9216ad36f6d7c69994cb192df28f6d325766dc2e0851f0c2809f438d7e5c221

RUN apt-get update \
    && apt-get install -y --no-install-recommends \
       ros-humble-nav2-msgs ros-humble-tf2-ros \
       python3-colcon-common-extensions python3-pytest python3-yaml \
    && rm -rf /var/lib/apt/lists/*
