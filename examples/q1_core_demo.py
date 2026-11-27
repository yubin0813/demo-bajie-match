"""题目一 · 核心逻辑教学版

只保留“让机械臂在 RViz 里分五段动起来”的最小代码：
    - 发布 /joint_states
    - 线性插值（50 Hz）
    - 五段动作 + 停顿
    - 记录每段结束时的关节值（打印，不写文件）

去掉了：读 JSONL、seed 采样、命令行参数、文件输出、错误处理。

运行前（三个终端）：
    1) source /opt/ros/humble/setup.bash
       ros2 launch bajie_robot display_fixed.launch.py
    2) 关闭 joint_state_publisher_gui（它会一直发全 0，和本脚本抢话题）：
       pkill -f "[j]oint_state_publisher_gui"
    3) python3 q1_core_demo.py
"""

import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState

# ---------------------------------------------------------------- 常量

# 顺序必须和 URDF 里的关节一致；下标用于“只改需要动的那几个”
NAMES = [
    'lift_joint',        # 0  升降（prismatic，0 ~ 0.44 m）
    'pitch_joint',       # 1  头部俯仰（revolute）
    'joint1',            # 2  机械臂
    'joint2',            # 3
    'joint3',            # 4
    'joint4',            # 5
    'joint5',            # 6
    'joint6',            # 7
    'arm_finger_joint1', # 8  夹爪
    'arm_finger_joint2', # 9
]

IDX = {
    'lift':    [0],
    'head':    [1],
    'arm':     [2, 3, 4, 5, 6, 7],
    'gripper': [8, 9],
}

# 五段动作的目标值（都在 URDF 限位内）
LIFT_TARGET = 0.25                                  # m
PITCH_TARGET = -0.17                                # rad
ARM_TARGET = [0.40, -0.86, 0.096, -0.26, -0.89, 0.05]  # rad
GRIPPER_OPEN = 0.29                                 # rad
GRIPPER_CLOSE = 0.0

MOVE_SEC = 3.0    # 每段移动时长
PAUSE_SEC = 5.0   # lift/head/arm 之后的停顿
HZ = 50           # 发布频率：50 Hz = 每 20 ms 一帧


# ---------------------------------------------------------------- 节点

class Q1Demo(Node):
    def __init__(self):
        super().__init__('q1_demo')
        self.pub = self.create_publisher(JointState, '/joint_states', 10)
        # 当前姿态：唯一需要维护的状态。下一段永远从这里出发。
        self.q = [0.0] * 10
        self.keyframes = []

    # ---- 第 1 层：发一帧 -------------------------------------------
    def send(self, q):
        """把一组 10 维关节值打包成 JointState 发出去。"""
        msg = JointState()
        # 时间戳必须是“当前时间”。设为 0 会导致 TF 打在时间 0，
        # robot_state_publisher 之后 RViz 按当前时间查不到，模型就不动。
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = NAMES
        msg.position = [float(x) for x in q]
        self.pub.publish(msg)
        # 记住刚发出去的值，作为下一段的起点
        self.q = list(msg.position)

    # ---- 第 2 层：走一段（本文件的核心） ---------------------------
    def move_to(self, target, move_sec):
        """从当前姿态线性插值到 target，历时 move_sec，按 HZ 发布。

        关键就是下面这行：
            q = q0 + (target - q0) * s       (s 从 0 到 1)
        s=0 在起点，s=1 到终点，中间值让 RViz 看起来是连续运动。
        """
        q0 = list(self.q)                    # 起点 = 当前姿态
        steps = max(1, int(move_sec * HZ))   # 3 秒 × 50 Hz = 150 步

        for k in range(steps + 1):
            s = k / steps
            q = [a + (b - a) * s for a, b in zip(q0, target)]
            self.send(q)
            time.sleep(1.0 / HZ)             # 时间在这里推进（不能省！）

    # ---- 第 3 层：只动“该动”的关节 ---------------------------------
    def phase(self, idxs, values, move_sec):
        """构造一个只改部分关节的目标，其余关节保持当前值。

        例如 lift 阶段：target = 当前姿态，只把 target[0] 改成目标高度。
        其他关节 a == b，插值时自然不动。
        """
        target = list(self.q)
        for i, v in zip(idxs, values):
            target[i] = float(v)
        self.move_to(target, move_sec)

    def hold(self, seconds):
        """停顿：什么都不发，姿态自然保持（TF 会留在缓存里）。"""
        time.sleep(seconds)

    def record(self, name):
        """记录该段结束时的完整关节状态（这里只打印，正式版写 JSONL）。"""
        snapshot = {n: round(float(v), 6) for n, v in zip(NAMES, self.q)}
        self.keyframes.append({'name': name, 'joint_state': snapshot})
        self.get_logger().info(f'[{name}] ' + ', '.join(f'{n}={v}' for n, v in snapshot.items()))

    # ---- 第 4 层：编排五段动作 -------------------------------------
    def run(self):
        # 1) 升降
        self.phase(IDX['lift'], [LIFT_TARGET], MOVE_SEC)
        self.hold(PAUSE_SEC)
        self.record('lift')

        # 2) 头部
        self.phase(IDX['head'], [PITCH_TARGET], MOVE_SEC)
        self.hold(PAUSE_SEC)
        self.record('head')

        # 3) 机械臂（6 个关节同时走）
        self.phase(IDX['arm'], ARM_TARGET, MOVE_SEC)
        self.hold(PAUSE_SEC)
        self.record('arm')

        # 4) 夹爪张开（题面未要求停顿）
        self.phase(IDX['gripper'], [GRIPPER_OPEN, GRIPPER_OPEN], MOVE_SEC)
        self.record('gripper_open')

        # 5) 夹爪闭合
        self.phase(IDX['gripper'], [GRIPPER_CLOSE, GRIPPER_CLOSE], MOVE_SEC)
        self.record('gripper_close')

        self.get_logger().info(f'完成，共 {len(self.keyframes)} 个 keyframe')


def main():
    rclpy.init()
    node = Q1Demo()
    time.sleep(1.0)      # 等 robot_state_publisher 建立连接，避免丢前几帧
    node.run()
    time.sleep(0.3)      # 让最后一帧发出去
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()