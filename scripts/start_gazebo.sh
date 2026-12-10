#!/bin/bash
source /opt/ros/humble/setup.bash
export TURTLEBOT3_MODEL=burger
export GAZEBO_MODEL_PATH=$HOME/dynamic_logistics_warehouse/models:$GAZEBO_MODEL_PATH
ros2 launch $HOME/robot_ws/warehouse/warehouse.launch.py world:=${1:-$HOME/robot_ws/warehouse/worlds/warehouse_shelves.world}
