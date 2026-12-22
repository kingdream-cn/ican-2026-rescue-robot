FROM ros:humble-ros-base-jammy@sha256:c9216ad36f6d7c69994cb192df28f6d325766dc2e0851f0c2809f438d7e5c221

RUN apt-get update \
    && apt-get install -y --no-install-recommends \
       ros-humble-nav2-msgs ros-humble-tf2-ros \
       python3-colcon-common-extensions python3-pytest python3-yaml python3-pip \
    && rm -rf /var/lib/apt/lists/*

# Test-only ONNX graph builder and CPU runtime; not bundled into the robot package.
RUN python3 -m pip install --no-cache-dir numpy==1.26.4 opencv-python-headless==4.11.0.86 onnxruntime==1.20.1 onnx==1.17.0
