#!/usr/bin/env python3
"""SO-101 机械臂运动控制节点

通过 joint_trajectory_controller 的 FollowJointTrajectory action 接口
发送关节轨迹目标。
"""

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.duration import Duration

from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint
from sensor_msgs.msg import JointState

from so101_control.joint_names import (
    JOINT_NAMES, JOINT_MAP, JOINT_LIMITS, HOME_POSITION
)


class ArmMover(Node):
    """机械臂运动控制节点"""

    def __init__(self):
        super().__init__('arm_mover')

        # 声明参数
        self.declare_parameter('action_name', '/arm_controller/follow_joint_trajectory')
        self.declare_parameter('default_duration', 3.0)

        action_name = self.get_parameter('action_name').value
        self.default_duration = self.get_parameter('default_duration').value

        # Action 客户端
        self._action_client = ActionClient(
            self, FollowJointTrajectory, action_name,
            callback_group=ReentrantCallbackGroup()
        )

        # 订阅当前关节状态，用于读取当前位置
        self._joint_state_sub = self.create_subscription(
            JointState, '/joint_states', self._joint_state_cb, 10
        )
        self.current_positions = {}

        self.get_logger().info(f'ArmMover 启动，action: {action_name}')

    # ---------- 回调 ----------

    def _joint_state_cb(self, msg: JointState):
        """缓存最新关节状态"""
        for name, pos in zip(msg.name, msg.position):
            self.current_positions[name] = pos

    # ---------- 工具方法 ----------

    def wait_for_server(self, timeout_sec=10.0) -> bool:
        """等待 action server 就绪"""
        self.get_logger().info('等待 action server...')
        ok = self._action_client.wait_for_server(timeout_sec=timeout_sec)
        if ok:
            self.get_logger().info('action server 已就绪')
        else:
            self.get_logger().error(f'action server 未在 {timeout_sec}s 内就绪')
        return ok

    @staticmethod
    def clamp_positions(positions, joint_names=None):
        """把关节角度裁剪到限位范围内"""
        names = joint_names or JOINT_NAMES
        clamped = []
        for name, pos in zip(names, positions):
            lo, hi = JOINT_LIMITS.get(name, (-3.14, 3.14))
            clamped.append(max(lo, min(hi, pos)))
        return clamped

    def get_current_positions(self):
        """读取当前关节位置，按 JOINT_NAMES 顺序返回"""
        return [self.current_positions.get(n, 0.0) for n in JOINT_NAMES]

    # ---------- 核心：发送轨迹 ----------

    def move_to(self, positions, duration=None, joint_names=None,
                wait=True, feedback_cb=None):
        """
        发送单点轨迹目标

        :param positions: 目标关节位置列表（弧度）
        :param duration: 运动时长（秒）
        :param joint_names: 关节名列表，默认用 JOINT_NAMES
        :param wait: 是否阻塞等待结果
        :param feedback_cb: 反馈回调函数
        :return: goal_handle（wait=False 时）或 result
        """
        names = joint_names or JOINT_NAMES
        dur = duration if duration is not None else self.default_duration

        if len(positions) != len(names):
            self.get_logger().error(
                f'关节数不匹配: 期望 {len(names)} 个，收到 {len(positions)} 个')
            return None

        # 限位裁剪
        positions = self.clamp_positions(positions, names)

        # 构造 goal
        goal_msg = FollowJointTrajectory.Goal()
        goal_msg.trajectory.joint_names = names

        point = JointTrajectoryPoint()
        point.positions = [float(p) for p in positions]
        point.velocities = [0.0] * len(names)
        point.accelerations = [0.0] * len(names)
        point.time_from_start = Duration(seconds=dur).to_msg()
        goal_msg.trajectory.points = [point]

        # 打印目标（语义名）
        pretty = ', '.join(
            f'{JOINT_MAP.get(n, n)}={p:.3f}' for n, p in zip(names, positions))
        self.get_logger().info(f'发送目标: {pretty} (耗时 {dur}s)')

        # 发送
        send_future = self._action_client.send_goal_async(
            goal_msg, feedback_callback=feedback_cb)

        if not wait:
            return send_future

        # 阻塞等待结果
        rclpy.spin_until_future_complete(self, send_future)
        goal_handle = send_future.result()
        if goal_handle is None:
            self.get_logger().error('Goal 被拒绝')
            return None

        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future)
        result = result_future.result().result
        if result.error_code == 0:
            self.get_logger().info('✓ 运动完成: Goal successfully reached!')
        else:
            self.get_logger().error(
                f'✗ 运动失败: code={result.error_code}, {result.error_string}')
        return result

    def move_home(self, duration=3.0):
        """回到 home 位姿"""
        return self.move_to(HOME_POSITION, duration=duration)

    def move_gripper(self, value, duration=1.0):
        """
        单独控制夹爪（保持其他关节不动）

        :param value: 0.0=闭合, 1.745=张开
        """
        current = self.get_current_positions()
        current[5] = value
        return self.move_to(current, duration=duration)


def main(args=None):
    rclpy.init(args=args)
    node = ArmMover()

    # 用多线程执行器，避免 action 回调阻塞
    executor = MultiThreadedExecutor()
    executor.add_node(node)

    try:
        if node.wait_for_server():
            # 示例：回 home → 移动到测试位姿 → 开合夹爪
            node.move_home(duration=3.0)
            node.move_to([0.3, 0.3, 0.3, 0.3, 0.0, 1.745], duration=3.0)
            node.move_gripper(0.0, duration=1.0)   # 闭合
            node.move_gripper(1.745, duration=1.0) # 张开
            node.move_home(duration=3.0)
    except KeyboardInterrupt:
        node.get_logger().info('收到中断信号，退出')
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()