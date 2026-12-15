#!/usr/bin/env python3
"""交互式机械臂控制，从命令行读取关节角度"""

import sys
import rclpy
from rclpy.executors import MultiThreadedExecutor

from so101_control.arm_mover import ArmMover
from so101_control.joint_names import JOINT_NAMES, JOINT_MAP


def print_help():
    print("""
命令:
  m 1 2 3 4 5 6      移动到指定角度（弧度）
  d 1 2 3 4 5 6      移动到指定角度（度）
  h                   回 home 位姿
  g 0|1               夹爪 0=闭合 1=张开
  p                   打印当前关节位置
  q                   退出
""")


def main(args=None):
    rclpy.init(args=args)
    node = ArmMover()
    executor = MultiThreadedExecutor()
    executor.add_node(node)

    if not node.wait_for_server():
        rclpy.shutdown()
        return

    print_help()
    while rclpy.ok():
        try:
            line = input('arm> ').strip()
        except (EOFError, KeyboardInterrupt):
            break

        if not line:
            continue
        parts = line.split()
        cmd = parts[0].lower()

        if cmd == 'q':
            break
        elif cmd == 'h':
            node.move_home()
        elif cmd == 'p':
            pos = node.get_current_positions()
            for n, p in zip(JOINT_NAMES, pos):
                print(f'  {JOINT_MAP[n]:>14s} ({n}): {p:+.4f} rad')
        elif cmd == 'g' and len(parts) >= 2:
            val = 1.74533 if parts[1] == '1' else 0.0
            node.move_gripper(val)
        elif cmd in ('m', 'd') and len(parts) >= 7:
            try:
                vals = [float(x) for x in parts[1:7]]
                if cmd == 'd':
                    import math
                    vals = [math.radians(v) for v in vals]
                node.move_to(vals)
            except ValueError:
                print('角度必须是数字')
        else:
            print_help()

    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()