#!/bin/bash
# Gazebo + TB3 + slam_toolbox 一键栈（全链仿真时钟）
source /opt/ros/jazzy/setup.bash
export GZ_SIM_RESOURCE_PATH=/opt/ros/jazzy/share/nav2_minimal_tb3_sim/models
cd slam-lab/gazebo_run

gz sim -r -s -v1 --headless-rendering tb3_world.sdf > gz_server.log 2>&1 &
sleep 10
ros2 launch nav2_minimal_tb3_sim spawn_tb3.launch.py > spawn.log 2>&1 &
sleep 12
ros2 launch slam_toolbox online_async_launch.py use_sim_time:=true > slam.log 2>&1 &
sleep 6

echo "=== 栈状态 ==="
gz service -l 2>/dev/null | wc -l
ros2 topic list 2>/dev/null | grep -E "scan|map|tf|clock"
