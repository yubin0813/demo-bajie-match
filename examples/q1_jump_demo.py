"""题目一 · 对照版：不插值（瞬移）

和 q1_core_demo.py 完全相同的五段动作，唯一区别：
    move_to()  →  jump_to()
    每段只发 **目标那一帧**，中间不插值，所以 RViz 里是“啪”地跳过去。

用途：和 q1_core_demo.py 轮流跑，直观对比“发一帧”与“发 150 帧”的差别。

运行：
    source /opt/ros/humble/setup.bash
    pkill -f "[j]oint_state_publisher_gui"     # 关掉滑块 GUI
    python3 q1_jump_demo.py
"""

import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState

NAMES = [
    'lift_joint', 'pitch_joint', 'joint1', 'joint2', 'joint3',
    'joint4', 'joint5', 'joint6', 'arm_finger_joint1', 'arm_finger_joint2',
]

IDX = {
    'lift': [0],
    'head': [1],
    'arm': [2, 3, 4, 5, 6, 7],
    'gripper': [8, 9],
}

LIFT_TARGET = 0.25
PITCH_TARGET = -0.17
ARM_TARGET = [0.40, -0.86, 0.096, -0.26, -0.89, 0.05]
GRIPPER_OPEN = 0.29
GRIPPER_CLOSE = 0.0

MOVE_SEC = 3.0    # 为了和插值版对比，瞬移版也等这么久
PAUSE_SEC = 5.0
HZ = 50           # 这里只用于“重复发几帧保证送达”，不影响瞬时性


class Q1JumpDemo(Node):
    def __init__(self):
        super().__init__('q1_jump_demo')
        self.pub = self.create_publisher(JointState, '/joint_states', 10)
        self.q = [0.0] * 10
        self.keyframes = []

    # ---- 发一帧 ----------------------------------------------------
    def send(self, q):
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = NAMES
        msg.position = [float(x) for x in q]
        self.pub.publish(msg)
        self.q = list(msg.position)

    # ---- 不插值：一步到位（这就是“瞬移”） --------------------------
    def jump_to(self, target, wait_sec):
        """只发目标帧，然后原地等，方便看清“跳过去”和“停住”。

        对比 q1_core_demo.move_to()：那边发 150 帧，这边发 1 帧。
        """
        # 连发 3 帧，避免刚启动时订阅端还没连上导致丢失
        for _ in range(3):
            self.send(target)
            time.sleep(1.0 / HZ)
        # 剩下的时间保持不动
        time.sleep(max(0.0, wait_sec - 3.0 / HZ))

    # ---- 只改需要动的关节 ------------------------------------------
    def phase(self, idxs, values, move_sec):
        target = list(self.q)
        for i, v in zip(idxs, values):
            target[i] = float(v)
        self.jump_to(target, move_sec)

    def hold(self, seconds):
        time.sleep(seconds)

    def record(self, name):
        snapshot = {n: round(float(v), 6) for n, v in zip(NAMES, self.q)}
        self.keyframes.append({'name': name, 'joint_state': snapshot})
        self.get_logger().info(f'[{name}] ' + ', '.join(f'{n}={v}' for n, v in snapshot.items()))

    def run(self):
        self.phase(IDX['lift'], [LIFT_TARGET], MOVE_SEC)
        self.hold(PAUSE_SEC)
        self.record('lift')

        self.phase(IDX['head'], [PITCH_TARGET], MOVE_SEC)
        self.hold(PAUSE_SEC)
        self.record('head')

        self.phase(IDX['arm'], ARM_TARGET, MOVE_SEC)
        self.hold(PAUSE_SEC)
        self.record('arm')

        self.phase(IDX['gripper'], [GRIPPER_OPEN, GRIPPER_OPEN], MOVE_SEC)
        self.record('gripper_open')

        self.phase(IDX['gripper'], [GRIPPER_CLOSE, GRIPPER_CLOSE], MOVE_SEC)
        self.record('gripper_close')

        self.get_logger().info(f'完成，共 {len(self.keyframes)} 个 keyframe')


def main():
    rclpy.init()
    node = Q1JumpDemo()
    time.sleep(1.0)
    node.run()
    time.sleep(0.3)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()