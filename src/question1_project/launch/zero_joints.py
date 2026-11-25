"""启动时发 2 秒零位关节状态，让 RViz 立刻显示完整机器人。

之后它自动退出，不会和 q1.py 抢 /joint_states。
"""

import time

import rclpy
from sensor_msgs.msg import JointState

NAMES = ['lift_joint', 'pitch_joint', 'joint1', 'joint2', 'joint3',
         'joint4', 'joint5', 'joint6', 'arm_finger_joint1', 'arm_finger_joint2']


def main():
    rclpy.init()
    node = rclpy.create_node('zero_joints')
    publisher = node.create_publisher(JointState, '/joint_states', 10)

    msg = JointState()
    msg.name = NAMES
    msg.position = [0.0] * len(NAMES)

    # 发 2 秒，20 Hz；只负责让 robot_state_publisher 建起全部 link 的 TF
    deadline = time.time() + 2.0
    while time.time() < deadline:
        msg.header.stamp = node.get_clock().now().to_msg()
        publisher.publish(msg)
        time.sleep(0.05)

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()