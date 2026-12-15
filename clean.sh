#!/bin/bash

echo "=== 开始执行 ROS2 环境核弹级清理 ==="

# 1. 先尝试优雅退出 (SIGINT)，给节点释放资源的机会
echo "step1: 尝试优雅关闭节点 (SIGINT)..."
pkill -2 -f ros2
pkill -2 -f move_group
pkill -2 -f gazebo
pkill -2 -f rviz2
sleep 2 # 等待 2 秒让节点自己清理

# 2. 停止 Daemon，防止它干扰后续清理
echo "step2: 停止 ROS2 Daemon..."
ros2 daemon stop > /dev/null 2>&1

# 3. 强制击杀所有漏网之鱼 (SIGKILL)
echo "step3: 强制击杀残留进程..."
pkill -9 -f ros2
pkill -9 -f move_group
pkill -9 -f moveit
pkill -9 -f gazebo
pkill -9 -f gz
pkill -9 -f rviz2
pkill -9 -f robot_state_publisher
pkill -9 -f controller_manager
pkill -9 -f spawner

# 4. 等待内核彻底回收资源（关键！）
sleep 3

# 5. 彻底清理 FastDDS 共享内存与锁文件
echo "step4: 清理共享内存与锁文件..."
# 删除 FastDDS 相关的共享内存段
rm -f /dev/shm/fastrtps_*
rm -f /dev/shm/sem.fastrtps_*
rm -f /dev/shm/fast_datasharing*
# 删除 ROS2 的日志锁文件，防止下次启动冲突
rm -rf ~/.ros/log/*
# 清理 /tmp 下的 launch 临时参数文件
rm -f /tmp/launch_params_*

# 6. 重启 Daemon
echo "step5: 重启 ROS2 Daemon..."
ros2 daemon start > /dev/null 2>&1

echo "=== 清理完成！当前节点列表： ==="
ros2 node list --no-daemon