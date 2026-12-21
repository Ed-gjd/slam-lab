#!/bin/bash
# 清场：停掉整套仿真栈。
# ★ 必须放在脚本文件里执行 ★
# 坑（2026-10-04 栽过）：把这些模式直接写在命令行里，pkill -f 会匹配到
# 调用者自己的 cmdline（因为 grep/echo 里也有同样的字面量），把自己 SIGKILL 掉。
# 放进文件执行时，调用者 cmdline 只有 "bash kill_stack.sh"，不会误伤。

for p in "gz sim" "slam_toolbox" "spawn_tb3" "static_transform_publisher" \
         "parameter_bridge" "ros2 launch" "async_slam_toolbox_node" "ros_gz" ; do
  pkill -9 -f "$p" 2>/dev/null
done
sleep 2
echo "--- 剩余 ---"
ps -eo pid,cmd | grep -E "gz sim|slam_toolbox|spawn_tb3|static_transform|parameter_bridge" | grep -v grep || echo "已清空"
