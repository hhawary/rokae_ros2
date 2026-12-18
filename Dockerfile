# ROS side of the xMate CR12 setup: ROS 2 Humble, MoveIt 2, ros2_control, the Isaac bridge and the monitor.
# Isaac Sim itself has its own image in the isaac_assets repository.
#
# Before building, put libxCoreSDK.a and libxMateModel.a in rokae_hardware/sdk/lib/ (see README). They are
# copied into the image, so do not push the image to a public registry unless the vendor's licence allows it.
FROM osrf/ros:humble-desktop

SHELL ["/bin/bash", "-c"]
WORKDIR /ws
COPY . /ws/src/rokae_ros2

RUN for f in libxCoreSDK.a libxMateModel.a; do \
      test -f src/rokae_ros2/rokae_hardware/sdk/lib/$f \
        || { echo "ERROR: rokae_hardware/sdk/lib/$f is missing; download the vendor SDK (see README)"; exit 1; }; \
    done

RUN apt-get update \
 && (rosdep init || true) && rosdep update --rosdistro humble \
 && rosdep install --from-paths src --ignore-src -r -y --rosdistro humble --skip-keys warehouse_ros_mongo \
 && apt-get install -y --no-install-recommends python3-pyqt5 iputils-ping fonts-dejavu-core \
 && rm -rf /var/lib/apt/lists/*

RUN source /opt/ros/humble/setup.bash && colcon build

COPY --chmod=755 docker/entrypoint.sh /entrypoint.sh
ENTRYPOINT ["/entrypoint.sh"]
CMD ["ros2", "launch", "rokae_hardware", "rokae_moveit_launch.py", "robot_type:=CR12", "use_fake_hardware:=true"]
