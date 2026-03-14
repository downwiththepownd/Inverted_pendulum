# Inverted_pendulum
Inverted Pendulum on a track simulated in Gazebo and controlled with ros2.

Download ros2 and gazebo folders

move ros2 folder into ros_ws

cd ~/ros_ws/ros2

colcon build --packages-select inverted_pendulum

colcon build --packages-select pendulum_pkg

source ~/ros2_ws/install/setup.bash

ros2 launch inverted_pendulum sim.launch.py

ros2 run pendulum_pkg control_node
