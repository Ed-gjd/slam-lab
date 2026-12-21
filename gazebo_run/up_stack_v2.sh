#!/bin/bash
# 站5 修复版一键栈：Gazebo + TB3 + ★静态TF补链★ + slam_toolbox(仿真钟)
#
# 站5 的病根（2026-10-04 勘误）：
#   spawn_tb3.launch.py 里没有 robot_state_publisher，也没有人补 base_footprint->base_scan。
#   而 hls_lfcd_lds 传感器写了 <gz_frame_id>base_scan</gz_frame_id>，scan 消息 frame_id=base_scan。
#   slam_toolbox 要把 scan 变到 odom：base_scan -> base_footprint -> odom，
#   第一环缺失 => MessageFilter 每条都丢，报 "earlier than all the data in the transform cache"。
#   跟时钟域无关（实测 scan 只落后 /clock 189ms，完全正常）。
#
# 偏移来源（gz_waffle.sdf.xacro 关节）：
#   base_footprint -(0,0,0.010)-> base_link -( -0.064,0,0.121 )-> base_scan
#   => base_footprint -( -0.064, 0, 0.131 )-> base_scan

source /opt/ros/jazzy/setup.bash
export GZ_SIM_RESOURCE_PATH=/opt/ros/jazzy/share/nav2_minimal_tb3_sim/models
cd slam-lab/gazebo_run

echo "[1/4] 启 Gazebo server (headless)"
gz sim -r -s -v1 --headless-rendering tb3_world.sdf > gz_server.log 2>&1 &
sleep 12

echo "[2/4] 生 TB3 + ros_gz 桥"
ros2 launch nav2_minimal_tb3_sim spawn_tb3.launch.py > spawn.log 2>&1 &
sleep 14

echo "[3/4] ★补 base_footprint -> base_scan 静态TF"
ros2 run tf2_ros static_transform_publisher \
  --x -0.064 --y 0.0 --z 0.131 --roll 0 --pitch 0 --yaw 0 \
  --frame-id base_footprint --child-frame-id base_scan > static_tf.log 2>&1 &
sleep 3

echo "[4/4] 启 slam_toolbox (use_sim_time=true + 本目录参数)"
ros2 launch slam_toolbox online_async_launch.py \
  use_sim_time:=true \
  slam_params_file:=$PWD/mapper_params_tb3.yaml > slam.log 2>&1 &
sleep 8

echo "=== 栈状态 ==="
ros2 topic list 2>/dev/null | grep -E "scan|map|tf|clock|odom"
echo "--- 丢帧数（应停在个位数并停止增长）---"
grep -c "Message Filter dropping" slam.log 2>/dev/null || echo 0
