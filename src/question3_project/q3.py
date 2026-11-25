"""题目三：在 Isaac Sim 中触碰玩具。

当前进度：Step 2 —— 读入测例，把玩具世界位姿换算到底盘坐标系。

用法：
    python3 src/question3_project/q3.py --dry-run
    python3 src/question3_project/q3.py --dry-run --only touch_toy_1

不开 --dry-run 时运行 Step 1 的节点连接测试。
"""

import argparse
import glob
import importlib.util
import json
import math
import os
import sys
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState

HERE = os.path.dirname(os.path.abspath(__file__))
BASE_DIR = os.path.abspath(os.path.join(HERE, '..', '..'))
DEFAULT_INPUT_DIR = os.path.join(BASE_DIR, 'inputs')
DEFAULT_OUTPUT_DIR = os.path.join(BASE_DIR, 'answers')

# 复用题二的 FK / 矩阵工具
J2_PATH = os.path.join(HERE, '..', 'question2_project', 'q2.py')
CTRL_TOPIC = '/actuator/motor/joint/ctrl'
STATE_TOPIC = '/joint_states'

ARM_JOINTS = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'joint6']
FINGER_JOINTS = ['arm_finger_joint1', 'arm_finger_joint2']
ALL_JOINTS = ['lift_joint', 'pitch_joint'] + ARM_JOINTS + FINGER_JOINTS

HZ = 50.0


def load_q2():
    spec = importlib.util.spec_from_file_location('q2_impl', J2_PATH)
    if spec is None or spec.loader is None:
        raise RuntimeError(f'无法加载 {J2_PATH}')
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


q2 = load_q2()


def load_cases(input_dir):
    """读目录下所有 q3*.jsonl，返回测例列表。"""
    cases = []
    for path in sorted(glob.glob(os.path.join(input_dir, 'q3*.jsonl'))):
        with open(path) as fin:
            for line in fin:
                if line.strip():
                    cases.append(json.loads(line))
    return cases


def toy_in_base(case):
    """玩具在底盘系下的位姿：(R_toy_base, t_toy_base)。"""
    base = case['base_footprint_in_world']
    R_bw = q2.rpy_to_R(*base['rpy'])
    t_bw = list(base['xyz'])

    toy = case['scene_object_in_world']
    R_tw = q2.rpy_to_R(*toy['rpy'])
    t_tw = list(toy['xyz'])

    R_wb, t_wb = q2.invert(R_bw, t_bw)
    R_tb = q2.mat_mul(R_wb, R_tw)
    t_tb = [t_wb[i] + q2.mat_vec(R_wb, t_tw)[i] for i in range(3)]
    return R_tb, t_tb


class Q3(Node):
    def __init__(self):
        super().__init__('q3')
        self.publisher_ = self.create_publisher(JointState, CTRL_TOPIC, 5)
        self.subscription_ = self.create_subscription(
            JointState, STATE_TOPIC, self.on_state, 10)
        self.state = None

    def on_state(self, msg):
        self.state = {}
        for name, pos in zip(msg.name, msg.position):
            self.state[name] = float(pos)

    def wait_state(self, timeout):
        deadline = time.time() + timeout
        while self.state is None and deadline >= time.time():
            rclpy.spin_once(self, timeout_sec=0.1)
        if self.state is None:
            self.get_logger().warn('超时')
            return False
        return True

    def send(self, target):
        msg = JointState()
        msg.name = list(target)
        msg.position = [float(v) for v in target.values()]
        msg.header.stamp = self.get_clock().now().to_msg()
        self.publisher_.publish(msg)


def main():
    parser = argparse.ArgumentParser(description='八界杯初赛 题目三：Isaac Sim 触碰玩具')
    parser.add_argument('--input-dir', default=DEFAULT_INPUT_DIR)
    parser.add_argument('--only', default=None)
    parser.add_argument('--z-offset', type=float, default=0.03)
    parser.add_argument('--dry-run', action='store_true')
    args = parser.parse_args()

    cases = load_cases(args.input_dir)
    if args.only:
        cases = [c for c in cases if c.get('id') == args.only]
    if not cases:
        print(f'[ERROR] {args.input_dir} 下没有匹配的 q3*.jsonl', file=sys.stderr)
        return 1

    if args.dry_run:
        for case in cases:
            _, t_toy_base = toy_in_base(case)
            target = [t_toy_base[0], t_toy_base[1], t_toy_base[2] + args.z_offset]
            print(f'[CASE] {case["id"]} ({case.get("name", "")})')
            print(f'  toy(base)    = [{t_toy_base[0]:.4f}, {t_toy_base[1]:.4f}, '
                  f'{t_toy_base[2]:.4f}]')
            print(f'  target(base) = [{target[0]:.4f}, {target[1]:.4f}, '
                  f'{target[2]:.4f}]  (z_offset={args.z_offset:+.3f})')
        return 0

    rclpy.init()
    node = Q3()
    if not node.wait_state(10.0):
        rclpy.shutdown()
        return 1
    print(node.state)
    node.send({'joint1': 0.1})
    end = time.time() + 2
    while time.time() < end:
        rclpy.spin_once(node, timeout_sec=0.1)
    print(node.state['joint1'])
    node.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())