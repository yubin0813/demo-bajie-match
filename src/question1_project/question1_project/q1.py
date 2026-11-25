"""题目一：关节分步驱动 + RViz 展示（批量读取 inputs/ 下的 jsonl）。

约定：
    ~/bajie-match/inputs/q1*.jsonl    官方/评测准备好的输入文件（每行一个测例）
    ~/bajie-match/answers/*.jsonl     对应输出，文件名把 input 换成 output

用法：
    source /opt/ros/humble/setup.bash
    python3 q1.py
    python3 q1.py --input-dir /path/to/inputs --output-dir /path/to/answers

每个测例的输入字段：id / step / seed / move_sec / pause_sec
每个测例输出一行 JSON：id / step / keyframes / final_joint_state
"""

import argparse
import glob
import json
import os
import random
import sys
import threading
import time
import xml.etree.ElementTree as ET

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState

BASE_DIR = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..', '..'))
DEFAULT_INPUT_DIR = os.path.join(BASE_DIR, 'inputs')
DEFAULT_OUTPUT_DIR = os.path.join(BASE_DIR, 'answers')
DEFAULT_URDF = os.path.join(BASE_DIR, 'src/question2_project/model/bajie_robot.urdf')

NAMES = ['lift_joint', 'pitch_joint', 'joint1', 'joint2', 'joint3',
         'joint4', 'joint5', 'joint6', 'arm_finger_joint1', 'arm_finger_joint2']

STATE_TOPIC = '/joint_states'


def _tee_output(path):
    """把 stdout/stderr 同时写到终端和日志文件。"""
    os.makedirs(os.path.dirname(path), exist_ok=True)
    log_file = open(path, 'w', encoding='utf-8', buffering=1)
    lock = threading.Lock()

    original = {}

    def hook(fd):
        saved = os.dup(fd)
        read_fd, write_fd = os.pipe()
        os.dup2(write_fd, fd)
        os.close(write_fd)

        def pump():
            while True:
                try:
                    data = os.read(read_fd, 4096)
                except OSError:
                    break
                if not data:
                    break
                os.write(saved, data)
                with lock:
                    log_file.write(data.decode('utf-8', 'replace'))
                    log_file.flush()

        threading.Thread(target=pump, daemon=True).start()
        original[fd] = saved

    sys.stdout.flush()
    sys.stderr.flush()
    hook(1)
    hook(2)
    return log_file
HZ = 50.0
STARTUP_WAIT = 1.0


def load_limits(path):
    """从 URDF 读关节限位，避免和模型各写一份。"""
    limits = {}
    for joint in ET.parse(path).getroot().findall('joint'):
        limit = joint.find('limit')
        if limit is None:
            continue
        lower, upper = limit.get('lower'), limit.get('upper')
        if lower is None or upper is None:
            continue
        limits[joint.get('name')] = (float(lower), float(upper))
    return limits


LIMITS = load_limits(DEFAULT_URDF)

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
        return input_name.replace('input', 'output', 1)
    stem, ext = os.path.splitext(input_name)
    return f'{stem}_output{ext or ".jsonl"}'


class Q1(Node):
    def __init__(self):
        super().__init__('q1')
        self.publisher_ = self.create_publisher(JointState, STATE_TOPIC, 5)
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

    def move_to(self, move_sec, target, hz=HZ):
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
        step = inp.get('step', 'all')
        lift, pitch, arm, open_v = targets_from_seed(seed)

        def do_lift():
            self.phase(self.idx['lift'], [lift], move)
            self.hold(pause)
            self.record('lift')

        def do_head():
            self.phase(self.idx['head'], [pitch], move)
            self.hold(pause)
            self.record('head')

        def do_arm():
            self.phase(self.idx['arm'], arm, move)
            self.hold(pause)
            self.record('arm')

        def do_gripper():
            self.phase(self.idx['gripper'], [open_v, open_v], move)
            self.record('gripper_open')
            self.phase(self.idx['gripper'], [0.0, 0.0], move)
            self.record('gripper_close')

        if step == 'all':
            do_lift()
            do_head()
            do_arm()
            do_gripper()
        elif step == 'lift':
            do_lift()
        elif step == 'head':
            do_head()
        elif step == 'arm':
            do_arm()
        elif step == 'gripper':
            do_gripper()
        else:
            raise ValueError(f'未知 step: {step}')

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
    parser.add_argument('--log-file', default=os.path.join(BASE_DIR, 'assets', 'q1_run.log'),
                        help='运行日志路径；传空字符串则不写文件')
    args = parser.parse_args()

    log_handle = None
    if args.log_file:
        log_handle = _tee_output(args.log_file)

    input_files = sorted(glob.glob(os.path.join(args.input_dir, 'q1*.jsonl')))
    if not input_files:
        print(f'[ERROR] {args.input_dir} 下没有 q1*.jsonl 输入', file=sys.stderr)
        if log_handle is not None:
            log_handle.flush()
            time.sleep(0.1)
        return 1
    os.makedirs(args.output_dir, exist_ok=True)
    print(f'[INFO] 输入目录: {args.input_dir}（{len(input_files)} 个文件）')
    print(f'[INFO] 输出目录: {args.output_dir}')

    rclpy.init()
    node = Q1()
    time.sleep(STARTUP_WAIT)  # 等 robot_state_publisher 连接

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
    if log_handle is not None:
        sys.stdout.flush()
        sys.stderr.flush()
        log_handle.flush()
        time.sleep(0.1)
    return 0 if failed == 0 else 1


if __name__ == '__main__':
    sys.exit(main())