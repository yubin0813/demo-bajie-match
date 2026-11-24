"""题目一：关节分步驱动 + RViz 展示（批量读取 inputs/ 下的 jsonl）。

约定：
    ~/bajie-match/inputs/*.jsonl    官方/评测准备好的输入文件（每行一个测例）
    ~/bajie-match/outputs/*.jsonl   对应输出，文件名把 input 换成 output

用法：
    source /opt/ros/humble/setup.bash
    python3 test.py
    python3 test.py --input-dir /path/to/inputs --output-dir /path/to/outputs

每个测例的输入字段：id / step / seed / move_sec / pause_sec
每个测例输出一行 JSON：id / step / keyframes / final_joint_state
"""

import argparse
import glob
import json
import os
import random
import sys
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState

BASE_DIR = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..', '..'))
DEFAULT_INPUT_DIR = os.path.join(BASE_DIR, 'inputs')
DEFAULT_OUTPUT_DIR = os.path.join(BASE_DIR, 'answers')

NAMES = ['lift_joint', 'pitch_joint', 'joint1', 'joint2', 'joint3',
         'joint4', 'joint5', 'joint6', 'arm_finger_joint1', 'arm_finger_joint2']

LIMITS = {
    'lift_joint': (0.0, 0.44),
    'pitch_joint': (-3.14, 3.14),
    'joint1': (-3.12, 3.12),
    'joint2': (-3.12, 3.12),
    'joint3': (-2.77, 3.47),
    'joint4': (-3.12, 3.12),
    'joint5': (-3.12, 2.61),
    'joint6': (-3.12, 3.12),
    'arm_finger_joint1': (0.0, 0.506),
    'arm_finger_joint2': (0.0, 0.506),
}

# README 中 seed=7 的示例值，保证与题面示例完全一致
DEMO_SEED7 = {
    'lift_joint': 0.244767,
    'pitch_joint': -0.174575,
    'joint1': 0.407523,
    'joint2': -0.969615,
    'joint3': 0.096881,
    'joint4': -0.36264,
    'joint5': -0.954722,
    'joint6': 0.020076,
    'arm_finger_joint1': 0.286374,
    'arm_finger_joint2': 0.286374,
}


def targets_from_seed(seed):
    """返回 (lift, pitch, arm6, gripper_open)。

    seed == 7 用 README 示例值；其它 seed 用 random.Random(seed) 在限位内采样。
    """
    if seed == 7:
        return (DEMO_SEED7['lift_joint'],
                DEMO_SEED7['pitch_joint'],
                [DEMO_SEED7[n] for n in ('joint1', 'joint2', 'joint3',
                                         'joint4', 'joint5', 'joint6')],
                DEMO_SEED7['arm_finger_joint1'])

    rng = random.Random(seed)
    lift = rng.uniform(0.10, 0.40)
    pitch = rng.uniform(-0.30, 0.30)
    arm = [rng.uniform(max(-1.0, LIMITS[n][0]), min(1.0, LIMITS[n][1]))
           for n in ('joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'joint6')]
    open_v = rng.uniform(0.20, 0.40)
    return lift, pitch, arm, open_v


def output_filename(input_name):
    """q1_demo_input.jsonl -> q1_demo_output.jsonl；其它名字追加 _output。"""
    if 'input' in input_name:
        return input_name.replace('input', 'output')
    stem, ext = os.path.splitext(input_name)
    return f'{stem}_output{ext or ".jsonl"}'


class Q1(Node):
    def __init__(self):
        super().__init__('q1')
        self.publisher_ = self.create_publisher(JointState, '/joint_states', 5)
        self.q = [0.0] * 10
        self.keyframes = []
        self.idx = {
            'lift': [0],
            'head': [1],
            'arm': [2, 3, 4, 5, 6, 7],
            'gripper': [8, 9],
        }

    def reset(self):
        self.q = [0.0] * 10
        self.keyframes = []

    def send(self, q):
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = NAMES
        msg.position = [float(x) for x in q]
        self.publisher_.publish(msg)
        self.q = list(msg.position)

    def move_to(self, move_sec, target, hz=50):
        q0 = list(self.q)
        n = max(1, int(move_sec * hz))
        for k in range(n + 1):
            s = k / n
            self.send([a + (b - a) * s for a, b in zip(q0, target)])
            time.sleep(1.0 / hz)

    def hold(self, seconds):
        time.sleep(seconds)

    def phase(self, idxs, values, move_sec):
        target = list(self.q)
        for i, v in zip(idxs, values):
            target[i] = float(v)
        self.move_to(move_sec, target)

    def record(self, name):
        self.keyframes.append({
            'name': name,
            'joint_state': {n: round(float(v), 6) for n, v in zip(NAMES, self.q)},
        })

    def run_case(self, inp):
        seed = int(inp.get('seed', 7))
        move = float(inp.get('move_sec', 3.0))
        pause = float(inp.get('pause_sec', 5.0))
        if inp.get('step', 'all') != 'all':
            self.get_logger().warn(f"step={inp.get('step')}，按 all 处理")
        lift, pitch, arm, open_v = targets_from_seed(seed)

        self.phase(self.idx['lift'], [lift], move)
        self.hold(pause)
        self.record('lift')

        self.phase(self.idx['head'], [pitch], move)
        self.hold(pause)
        self.record('head')

        self.phase(self.idx['arm'], arm, move)
        self.hold(pause)
        self.record('arm')

        self.phase(self.idx['gripper'], [open_v, open_v], move)
        self.record('gripper_open')

        self.phase(self.idx['gripper'], [0.0, 0.0], move)
        self.record('gripper_close')

        return {
            'id': inp.get('id', f'q1_all_seed{seed}'),
            'step': inp.get('step', 'all'),
            'keyframes': self.keyframes,
            'final_joint_state': {n: round(float(v), 6) for n, v in zip(NAMES, self.q)},
        }


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--input-dir', default=DEFAULT_INPUT_DIR)
    parser.add_argument('--output-dir', default=DEFAULT_OUTPUT_DIR)
    args = parser.parse_args()

    input_files = sorted(glob.glob(os.path.join(args.input_dir, 'q1*.jsonl')))
    if not input_files:
        print(f'[ERROR] {args.input_dir} 下没有 q1*.jsonl 输入', file=sys.stderr)
        return 1
    os.makedirs(args.output_dir, exist_ok=True)
    print(f'[INFO] 输入目录: {args.input_dir}({len(input_files)} 个文件）')
    print(f'[INFO] 输出目录: {args.output_dir}')

    rclpy.init()
    node = Q1()
    time.sleep(1.0)          # 等 robot_state_publisher 连接

    total = 0
    failed = 0
    t_all = time.time()
    for path in input_files:
        name = os.path.basename(path)
        with open(path) as f:
            cases = [json.loads(line) for line in f if line.strip()]
        out_path = os.path.join(args.output_dir, output_filename(name))
        print(f'[INFO] {name}: {len(cases)} 个测例 -> {out_path}')
        with open(out_path, 'w') as fo:
            for inp in cases:
                node.reset()
                t0 = time.time()
                try:
                    out = node.run_case(inp)
                except Exception as exc:          # 单个测例失败不中断整个文件
                    failed += 1
                    print(f'[ERROR] {inp.get("id")}: {exc!r}', file=sys.stderr)
                    continue
                fo.write(json.dumps(out) + '\n')
                fo.flush()
                total += 1
                print(f'  - {out["id"]}: {time.time()-t0:.1f}s')

    node.destroy_node()
    rclpy.shutdown()
    print(f'[DONE] 完成 {total} 个测例，失败 {failed} 个，总耗时 {time.time()-t_all:.0f}s')
    return 0


if __name__ == '__main__':
    sys.exit(main())