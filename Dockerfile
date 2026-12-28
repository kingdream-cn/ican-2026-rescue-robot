# Reproducible ROS 2 Humble build & regression-test environment
FROM ros:humble-ros-base-jammy

ENV DEBIAN_FRONTEND=noninteractive
WORKDIR /ros2_ws

RUN apt-get update \
    && apt-get install -y --no-install-recommends \
       ros-humble-nav2-msgs \
       ros-humble-tf2-ros \
       python3-colcon-common-extensions \
       python3-pytest \
       python3-yaml \
       python3-numpy \
    && rm -rf /var/lib/apt/lists/*

COPY land_clearance_real /ros2_ws/src/land_clearance_real

RUN /bin/bash -c "source /opt/ros/humble/setup.bash \
    && colcon build --packages-select land_clearance_real --symlink-install"

CMD ["/bin/bash", "-c", "source /opt/ros/humble/setup.bash && source /ros2_ws/install/setup.bash && PYTHONPATH=/ros2_ws/src/land_clearance_real pytest -v /ros2_ws/src/land_clearance_real/test/test_safety.py /ros2_ws/src/land_clearance_real/test/test_mvp_50pt.py /ros2_ws/src/land_clearance_real/test/test_ros_adapter.py"]
