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
import xml.etree.ElementTree as ET

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState

HERE = os.path.dirname(os.path.abspath(__file__))
BASE_DIR = os.path.abspath(os.path.join(HERE, '..', '..'))
DEFAULT_INPUT_DIR = os.path.join(BASE_DIR, 'inputs')
DEFAULT_OUTPUT_DIR = os.path.join(BASE_DIR, 'answers')
DEFAULT_URDF = os.path.join(BASE_DIR, 'src/question2_project/model/bajie_robot.urdf')

# 复用题二的 FK / 矩阵工具
J2_PATH = os.path.join(HERE, '..', 'question2_project', 'q2.py')
CTRL_TOPIC = '/actuator/motor/joint/ctrl'
STATE_TOPIC = '/joint_states'

ARM_JOINTS = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'joint6']
FINGER_JOINTS = ['arm_finger_joint1', 'arm_finger_joint2']
ALL_JOINTS = ['lift_joint', 'pitch_joint'] + ARM_JOINTS + FINGER_JOINTS

HZ = 50.0


def quintic(s):
    """五次多项式：两端速度和加速度为 0。"""
    return s * s * s * (10.0 - 15.0 * s + 6.0 * s * s)


def trapezoid(s, ramp=0.2):
    """梯形速度：前 20% 加速、中间匀速、最后 20% 减速。"""
    if s <= 0.0:
        return 0.0
    if s >= 1.0:
        return 1.0
    peak = 1.0 / (1.0 - ramp)
    if s < ramp:
        return peak * s * s / (2.0 * ramp)
    if s > 1.0 - ramp:
        return 1.0 - peak * (1.0 - s) ** 2 / (2.0 * ramp)
    return peak * (ramp / 2.0 + (s - ramp))


def profile_s(s, kind):
    if kind == 'linear':
        return s
    if kind == 'quintic':
        return quintic(s)
    return trapezoid(s)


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



def load_limits(path):
    """从 URDF 读关节限位：{关节名: (lower, upper)}。"""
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


def norm(v):
    return math.sqrt(sum(x * x for x in v))


def arm_fk(joints, chain, full_state, arm_q):
    """给定整机状态和 6 个臂关节，返回 (TCP 位置, R)。"""
    state = dict(full_state)
    state.update(arm_q)
    R, t = q2.fk(joints, chain, state)
    return list(t), R


def numeric_jacobian(joints, chain, full_state, q):
    """3x6 数值雅可比：d(TCP)/dq。"""
    p0, _ = arm_fk(joints, chain, full_state, q)
    jac = [[0.0] * 6 for _ in range(3)]
    eps = 1e-5
    for k, name in enumerate(ARM_JOINTS):
        bumped = dict(q)
        bumped[name] += eps
        p1, _ = arm_fk(joints, chain, full_state, bumped)
        for i in range(3):
            jac[i][k] = (p1[i] - p0[i]) / eps
    return jac, p0


def solve_linear(A, b):
    """3x3 线性方程组，列主元高斯消元。"""
    n = len(b)
    M = [list(A[i]) + [b[i]] for i in range(n)]
    for col in range(n):
        pivot = max(range(col, n), key=lambda r: abs(M[r][col]))
        M[col], M[pivot] = M[pivot], M[col]
        for row in range(col + 1, n):
            factor = M[row][col] / M[col][col]
            for k in range(col, n + 1):
                M[row][k] -= factor * M[col][k]
    x = [0.0] * n
    for row in range(n - 1, -1, -1):
        s = M[row][n] - sum(M[row][k] * x[k] for k in range(row + 1, n))
        x[row] = s / M[row][row]
    return x


def dls_step(jac, err):
    """阻尼最小二乘一步：dq = J^T (J J^T + λ²I)^-1 e，返回增量。"""
    lam = 1e-4
    A = [[sum(jac[i][k] * jac[j][k] for k in range(6)) + (lam if i == j else 0.0)
          for j in range(3)] for i in range(3)]
    y = solve_linear(A, err)
    dq = [sum(jac[i][k] * y[i] for i in range(3)) for k in range(6)]

    step = max(abs(v) for v in dq)
    if step > 0.2:
        dq = [v * 0.2 / step for v in dq]
    return dq


def make_seeds(init_q):
    """初始解 + joint1 / joint2 偏置，避免陷入局部极小。"""
    seeds = [dict(init_q)]
    for j1 in (-2.5, -1.5, -0.5, 0.5, 1.5, 2.5):
        seed = dict(init_q)
        seed['joint1'] = j1
        seeds.append(seed)
    for j2 in (0.0, 0.8, 1.6):
        seed = dict(init_q)
        seed['joint2'] = j2
        seeds.append(seed)
    return seeds


def solve_ik(joints, chain, full_state, target, limits, init_q, seeds, iters=250):
    """位置 IK，多起点，返回 (q, 位置误差)。"""
    best = None
    for seed in seeds:
        q = {name: seed[name] for name in ARM_JOINTS}
        for _ in range(iters):
            jac, p = numeric_jacobian(joints, chain, full_state, q)
            err = [target[i] - p[i] for i in range(3)]
            if norm(err) < 1e-4:
                break

            dq = dls_step(jac, err)
            for k, name in enumerate(ARM_JOINTS):
                lo, hi = limits.get(name, (-math.pi, math.pi))
                q[name] = min(max(q[name] + dq[k], lo), hi)

        p, _ = arm_fk(joints, chain, full_state, q)
        err = norm([target[i] - p[i] for i in range(3)])
        travel = sum(abs(q[n] - init_q[n]) for n in ARM_JOINTS)
        cost = err + 0.01 * travel
        if best is None or cost < best[0]:
            best = (cost, q, err)

    return best[1], best[2]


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

    def spin_once(self, timeout=0.05):
        rclpy.spin_once(self, timeout_sec=timeout)

    def move_to(self, target, duration, profile='trapezoid'):
        """按给定速度曲线，从当前实际位置走到 target。"""
        start = {name: self.state.get(name, 0.0) for name in target}
        steps = max(1, int(duration * HZ))
        for k in range(steps + 1):
            s = profile_s(k / steps, profile)
            current = {name: start[name] + (target[name] - start[name]) * s
                       for name in target}
            self.send(current)
            self.spin_once(0.0)
            time.sleep(1.0 / HZ)

    def wait_until(self, target, tolerance=0.02, timeout=5.0):
        """等实际关节角接近 target。"""
        deadline = time.time() + timeout
        while time.time() < deadline:
            self.spin_once(0.05)
            if self.state is None:
                continue
            if all(abs(self.state.get(n, 0.0) - v) < tolerance
                   for n, v in target.items()):
                return True
        return False


def with_fingers(arm_q, fingers):
    target = {n: arm_q[n] for n in ARM_JOINTS}
    target.update(fingers)
    return target


def servo_to(node, target, joints, chain, limits, fingers, q_ref, args):
    """闭环修正：读实际关节角，算 TCP 误差，积分修正目标。"""
    for it in range(args.servo_iters):
        actual = {n: node.state.get(n, 0.0) for n in ALL_JOINTS}
        actual_arm = {n: actual[n] for n in ARM_JOINTS}

        jac, p = numeric_jacobian(joints, chain, actual, actual_arm)
        err = [target[i] - p[i] for i in range(3)]
        dist = norm(err)
        print(f'  servo {it}: TCP 误差 = {dist * 1000:.1f} mm')
        if dist < args.tol:
            break

        dq = dls_step(jac, err)
        for k, name in enumerate(ARM_JOINTS):
            lo, hi = limits.get(name, (-math.pi, math.pi))
            q_ref[name] = min(max(q_ref[name] + args.servo_gain * dq[k], lo), hi)

        node.move_to(with_fingers(q_ref, fingers), args.servo_sec, args.profile)

        deadline = time.time() + 0.2
        while time.time() < deadline:
            node.spin_once(0.05)


def run_case(node, case, joints, chain, limits, args):
    case_id = case['id']
    init_state = {n: float(case['joint_state'].get(n, 0.0)) for n in ALL_JOINTS}
    fingers = {n: init_state[n] for n in FINGER_JOINTS}

    print(f'[CASE] {case_id} ({case.get("name", "")})')

    if not node.wait_state(10.0):
        raise RuntimeError('没有收到 /joint_states')

    init_target = with_fingers(init_state, fingers)
    node.move_to(init_target, args.reset_sec, args.profile)
    node.wait_until(init_target, timeout=args.settle_sec)

    _, toy_base = toy_in_base(case)
    target = [toy_base[0], toy_base[1], toy_base[2] + args.z_offset]
    print(f'  target(base) = [{target[0]:.4f}, {target[1]:.4f}, {target[2]:.4f}]')

    init_q = {n: init_state[n] for n in ARM_JOINTS}
    q_goal, err = solve_ik(joints, chain, init_state, target, limits,
                           init_q, make_seeds(init_q))
    print(f'  IK err = {err * 1000:.2f} mm, q = ' +
          ', '.join(f'{n}={q_goal[n]:.2f}' for n in ARM_JOINTS))

    node.move_to(with_fingers(q_goal, fingers), args.move_sec, args.profile)
    node.wait_until(with_fingers(q_goal, fingers), timeout=args.settle_sec)

    q_ref = dict(q_goal)
    servo_to(node, target, joints, chain, limits, fingers, q_ref, args)

    hold_until = time.time() + args.hold_sec
    while time.time() < hold_until:
        node.spin_once(0.05)

    actual = {n: node.state.get(n, 0.0) for n in ALL_JOINTS}

    R_link, t_link = q2.fk(joints, chain, actual)
    R_inv, t_inv = q2.invert(R_link, t_link)

    R_toy_base, t_toy_base = toy_in_base(case)
    R_toy_link = q2.mat_mul(R_inv, R_toy_base)
    t_toy_link = [t_inv[i] + q2.mat_vec(R_inv, t_toy_base)[i] for i in range(3)]

    answer = {
        'id': case_id,
        'final_joint_state': {n: round(actual[n], 6) + 0.0 for n in ALL_JOINTS},
        'objects_link_in_base_footprint': q2.pose_dict(R_link, t_link),
        'scene_object_in_objects_link': q2.pose_dict(R_toy_link, t_toy_link),
    }

    dist = norm([t_link[i] - t_toy_base[i] for i in range(3)])
    print(f'  TCP 与玩具距离 = {dist * 1000:.1f} mm')
    return answer


def main():
    parser = argparse.ArgumentParser(description='八界杯初赛 题目三：Isaac Sim 触碰玩具')
    parser.add_argument('--input-dir', default=DEFAULT_INPUT_DIR)
    parser.add_argument('--output-dir', default=DEFAULT_OUTPUT_DIR)
    parser.add_argument('--only', default=None)
    parser.add_argument('--z-offset', type=float, default=0.03)
    parser.add_argument('--dry-run', action='store_true')
    parser.add_argument('--reset-sec', type=float, default=4.0)
    parser.add_argument('--move-sec', type=float, default=6.0)
    parser.add_argument('--hold-sec', type=float, default=1.5)
    parser.add_argument('--settle-sec', type=float, default=4.0)
    parser.add_argument('--profile', default='trapezoid',
                        choices=['linear', 'quintic', 'trapezoid'])
    parser.add_argument('--servo-iters', type=int, default=6)
    parser.add_argument('--servo-sec', type=float, default=1.0)
    parser.add_argument('--servo-gain', type=float, default=0.7)
    parser.add_argument('--tol', type=float, default=0.005)
    args = parser.parse_args()

    cases = load_cases(args.input_dir)
    if args.only:
        cases = [c for c in cases if c.get('id') == args.only]
    if not cases:
        print(f'[ERROR] {args.input_dir} 下没有匹配的 q3*.jsonl', file=sys.stderr)
        return 1

    joints = q2.load_joints(DEFAULT_URDF)
    chain = q2.build_chain(joints)
    limits = load_limits(DEFAULT_URDF)

    if args.dry_run:
        for case in cases:
            _, t_toy_base = toy_in_base(case)
            target = [t_toy_base[0], t_toy_base[1], t_toy_base[2] + args.z_offset]
            print(f'[CASE] {case["id"]} ({case.get("name", "")})')
            print(f'  toy(base)    = [{t_toy_base[0]:.4f}, {t_toy_base[1]:.4f}, '
                  f'{t_toy_base[2]:.4f}]')
            print(f'  target(base) = [{target[0]:.4f}, {target[1]:.4f}, '
                  f'{target[2]:.4f}]  (z_offset={args.z_offset:+.3f})')

            init_state = {n: float(case['joint_state'].get(n, 0.0))
                          for n in ALL_JOINTS}
            init_q = {n: init_state[n] for n in ARM_JOINTS}
            q_goal, err = solve_ik(joints, chain, init_state, target, limits,
                                   init_q, make_seeds(init_q))
            print(f'  IK err = {err * 1000:.2f} mm, q = ' +
                  ', '.join(f'{n}={q_goal[n]:.2f}' for n in ARM_JOINTS))
        return 0

    rclpy.init()
    node = Q3()
    answers = []
    failed = 0
    try:
        for case in cases:
            try:
                answer = run_case(node, case, joints, chain, limits, args)
            except Exception as exc:
                failed += 1
                print(f'[ERROR] {case.get("id")}: {exc!r}', file=sys.stderr)
                continue
            if answer:
                answers.append(answer)
    finally:
        node.destroy_node()
        rclpy.shutdown()

    if answers:
        os.makedirs(args.output_dir, exist_ok=True)
        out_path = os.path.join(args.output_dir, 'q3_demo_output.jsonl')
        with open(out_path, 'w') as fout:
            for answer in answers:
                fout.write(json.dumps(answer) + '\n')
        print(f'[DONE] {len(answers)} 个测例 -> {out_path}')

    print(f'[DONE] 完成 {len(answers)} 个，失败 {failed} 个')
    return 0 if failed == 0 else 1


if __name__ == '__main__':
    sys.exit(main())