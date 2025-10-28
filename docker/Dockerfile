FROM osrf/ros:humble-desktop
RUN apt-get update && apt-get install -y --no-install-recommends python3-pip python3-colcon-common-extensions && rm -rf /var/lib/apt/lists/*
WORKDIR /ws
COPY . /ws
RUN . /opt/ros/humble/setup.sh && colcon build --symlink-install
SHELL ["/bin/bash","-c"]
CMD source /opt/ros/humble/setup.bash && source /ws/install/setup.bash &&     ros2 run ekf_jpda sim_pub --ros-args -p rate:=10 -p targets:=5 -p clutter:=2 &     ros2 launch ekf_jpda tracker.launch.py
