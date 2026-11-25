"""题目三：在 Isaac Sim 中触碰玩具。

整体流程：
    读 q3*.jsonl（玩具世界位姿）
      -> 换算到基座系（toy_in_base）
      -> 位置 IK 求 6 个臂关节（solve_ik）
      -> 50 Hz 五次/梯形插值发布目标角（move_to）
      -> 读实际 /joint_states 做闭环修正（servo_to）
      -> 用实际关节角做 FK，写 answers/q3_demo_output.jsonl

用法：
    python3 src/question3_project/q3.py --dry-run          # 只规划，不动机器人
    python3 src/question3_project/q3.py                    # 全部测例
    python3 src/question3_project/q3.py --only touch_toy_1 # 只跑一个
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
import rclpy.logging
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

LIFT_JOINT = 'lift_joint'
PITCH_JOINT = 'pitch_joint'
ARM_JOINTS = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'joint6']
FINGER_JOINTS = ['arm_finger_joint1', 'arm_finger_joint2']
# 位置 IK：升降 + 6 个臂关节。
# pitch_joint 是头部俯仰（lift_link -> head_pitch_link），不在手臂链上，不参与。
IK_JOINTS = [LIFT_JOINT] + ARM_JOINTS
# 控制消息发升降 + 6 臂 + 2 手指，不动头部
CONTROL_JOINTS = IK_JOINTS + FINGER_JOINTS
# 读取/写答案仍用完整的 10 个关节
ALL_JOINTS = [PITCH_JOINT] + CONTROL_JOINTS

# 控制频率：50 Hz，即每 20 ms 发一帧关节目标
LOGGER = rclpy.logging.get_logger('q3')

HZ = 50.0

# 数值参数（集中在此，避免散落在函数里）
STATE_TIMEOUT = 10.0      # 等 /joint_states 的默认超时（秒）
IK_EPS = 1e-5             # 数值雅可比差分步长（弧度）
IK_DAMPING = 1e-4         # 阻尼最小二乘的 λ²
IK_MAX_STEP = 0.2         # 单次迭代最大关节增量（弧度）
IK_TRAVEL_WEIGHT = 0.01   # 多解时对关节行程的惩罚权重
IK_LIFT_WEIGHT = 2.0      # 升降 1 米折算成多少弧度的行程
FINGER_LENGTH = 0.1       # 指尖到手指关节的估算长度（米）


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
    """按路径加载题二的 q2.py，复用 FK / 矩阵工具。"""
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
            for lineno, line in enumerate(fin, 1):
                if not line.strip():
                    continue
                try:
                    cases.append(json.loads(line))
                except json.JSONDecodeError as exc:
                    LOGGER.warn(f'[WARN] 跳过坏行 {path}:{lineno}: {exc}')
    return cases


def toy_in_base(case):
    """玩具在底盘系下的位姿：(R_toy_base, t_toy_base)。"""
    # 底盘在世界系下的位姿 T_base_world
    for key in ('base_footprint_in_world', 'scene_object_in_world'):
        if key not in case:
            raise ValueError(f'{case.get("id")} 缺少字段 {key}')

    base = case['base_footprint_in_world']
    R_bw = q2.rpy_to_R(*base['rpy'])
    t_bw = list(base['xyz'])

    # 玩具在世界系下的位姿 T_toy_world
    toy = case['scene_object_in_world']
    R_tw = q2.rpy_to_R(*toy['rpy'])
    t_tw = list(toy['xyz'])

    # T_base_world 的逆：世界系 -> 底盘系
    R_wb, t_wb = q2.invert(R_bw, t_bw)

    # T_toy_base = T_base_world^-1 * T_toy_world
    R_tb = q2.mat_mul(R_wb, R_tw)
    t_tb = [t_wb[i] + q2.mat_vec(R_wb, t_tw)[i] for i in range(3)]
    return R_tb, t_tb



def load_limits(path):
    """从 URDF 读关节限位：{关节名: (lower, upper)}。"""
    limits = {}
    # 只取带 <limit> 的关节；没有 limit 的（fixed / continuous）跳过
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
    """给定整机状态和臂关节，返回 (TCP 位置, R)。"""
    state = dict(full_state)
    state.update(arm_q)
    R, t = q2.fk(joints, chain, state)
    return list(t), R


TOOL_DOWN = [0.0, 0.0, -1.0]


def norm(v):
    return math.sqrt(sum(x * x for x in v))


def tool_z(R):
    """工具坐标系 z 轴（夹爪接近方向）在基座系中的方向。"""
    return [R[0][2], R[1][2], R[2][2]]


def rotvec_between(a, b):
    """把方向 a 转到方向 b 的最小旋转向量。"""
    na, nb = norm(a), norm(b)
    if na == 0.0 or nb == 0.0:
        return [0.0, 0.0, 0.0]
    a = [x / na for x in a]
    b = [x / nb for x in b]
    c = max(-1.0, min(1.0, sum(a[i] * b[i] for i in range(3))))
    angle = math.acos(c)
    if angle < 1e-9:
        return [0.0, 0.0, 0.0]
    axis = [a[1] * b[2] - a[2] * b[1],
            a[2] * b[0] - a[0] * b[2],
            a[0] * b[1] - a[1] * b[0]]
    n = norm(axis)
    if n < 1e-12:
        return [0.0, 0.0, 0.0]
    return [axis[i] / n * angle for i in range(3)]


def ik_residual(target, p, R, rot_weight):
    """6 维残差：3 位置 + 3 姿态（工具 z 轴朝下，yaw 自由）。"""
    res = [target[i] - p[i] for i in range(3)]
    tilt = rotvec_between(tool_z(R), TOOL_DOWN)
    res += [rot_weight * v for v in tilt]
    return res


def numeric_jacobian(joints, chain, full_state, q, target, rot_weight):
    """6xN 数值雅可比：前 3 行位置，后 3 行工具朝向。"""
    p0, R0 = arm_fk(joints, chain, full_state, q)
    e0 = ik_residual(target, p0, R0, rot_weight)

    jac = [[0.0] * len(IK_JOINTS) for _ in range(6)]
    eps = IK_EPS
    for k, name in enumerate(IK_JOINTS):
        bumped = dict(q)
        bumped[name] += eps
        p1, R1 = arm_fk(joints, chain, full_state, bumped)
        e1 = ik_residual(target, p1, R1, rot_weight)
        for i in range(6):
            jac[i][k] = (e1[i] - e0[i]) / eps
    return jac, e0


def solve_linear(A, b):
    """n 维线性方程组，列主元高斯消元。"""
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


def dls_step(jac, res):
    """阻尼最小二乘一步：dq = J^T (J J^T + λ²I)^-1 e。"""
    lam = IK_DAMPING
    A = [[sum(jac[i][k] * jac[j][k] for k in range(len(jac[0])))
          + (lam if i == j else 0.0) for j in range(6)] for i in range(6)]
    y = solve_linear(A, res)
    # 雅可比是 d(residual)/dq，修正方向取负号
    dq = [-sum(jac[i][k] * y[i] for i in range(6)) for k in range(len(jac[0]))]

    step = max(abs(v) for v in dq)
    if step > IK_MAX_STEP:
        dq = [v * IK_MAX_STEP / step for v in dq]
    return dq


def make_seeds(init_q):
    """初始解 + 升降 / joint1 / joint2 偏置，避免局部极小。"""
    seeds = [dict(init_q)]
    for lift in (0.10, 0.20):
        seed = dict(init_q)
        seed[LIFT_JOINT] = lift
        seeds.append(seed)
    for j1 in (-1.5, -0.5, 0.5, 1.5):
        seed = dict(init_q)
        seed['joint1'] = j1
        seeds.append(seed)
    for j2 in (0.0, 0.8):
        seed = dict(init_q)
        seed['joint2'] = j2
        seeds.append(seed)
    return seeds


def solve_ik(joints, chain, full_state, target, limits, init_q, seeds,
             rot_weight=0.3, iters=120):
    """位置 + 工具朝下，多起点 IK。返回 (q, 位置误差, 倾斜角)。"""
    best = None
    for seed in seeds:
        q = {name: seed[name] for name in IK_JOINTS}
        for _ in range(iters):
            jac, res = numeric_jacobian(joints, chain, full_state, q, target, rot_weight)
            pos_err = norm(res[:3])
            tilt = norm(res[3:]) / max(rot_weight, 1e-9)
            if pos_err < 1e-4 and tilt < 0.005:
                break

            dq = dls_step(jac, res)
            for k, name in enumerate(IK_JOINTS):
                lo, hi = limits.get(name, (-math.pi, math.pi))
                q[name] = min(max(q[name] + dq[k], lo), hi)

        p, R = arm_fk(joints, chain, full_state, q)
        pos_err = norm([target[i] - p[i] for i in range(3)])
        tilt = norm(rotvec_between(tool_z(R), TOOL_DOWN))
        travel = sum(abs(q[n] - init_q[n]) for n in ARM_JOINTS)
        travel += IK_LIFT_WEIGHT * abs(q[LIFT_JOINT] - init_q[LIFT_JOINT])
        cost = pos_err + 0.1 * tilt + IK_TRAVEL_WEIGHT * travel
        if best is None or cost < best[0]:
            best = (cost, q, pos_err, tilt)

    return best[1], best[2], best[3]


class Q3(Node):
    def __init__(self):
        super().__init__('q3')
        self.publisher_ = self.create_publisher(JointState, CTRL_TOPIC, 5)
        self.subscription_ = self.create_subscription(
            JointState, STATE_TOPIC, self.on_state, 10)
        self.state = None

    def on_state(self, msg):
        # JointState 是“名字列表 + 位置列表”，转成 {关节名: 角度} 方便按名取
        self.state = {}
        for name, pos in zip(msg.name, msg.position):
            self.state[name] = float(pos)

    def wait_state(self, timeout):
        # 等第一帧 /joint_states；spin_once 才会触发 on_state
        deadline = time.time() + timeout
        while self.state is None and deadline >= time.time():
            rclpy.spin_once(self, timeout_sec=0.1)
        if self.state is None:
            self.get_logger().warn('超时')
            return False
        return True

    def send(self, target):
        # target 是 {关节名: 目标角}，name 与 position 必须一一对应
        msg = JointState()
        msg.name = list(target)
        msg.position = [float(v) for v in target.values()]
        msg.header.stamp = self.get_clock().now().to_msg()
        self.publisher_.publish(msg)

    def spin_once(self, timeout=0.05):
        rclpy.spin_once(self, timeout_sec=timeout)

    def move_to(self, target, duration, profile='trapezoid'):
        """按给定速度曲线，从当前实际位置走到 target。"""
        # 起点取“实际值”，而不是上一条指令，避免误差累积
        start = {name: self.state.get(name, 0.0) for name in target}
        steps = max(1, int(duration * HZ))

        # 每 20 ms 发一帧插值后的目标
        for k in range(steps + 1):
            s = profile_s(k / steps, profile)
            current = {name: start[name] + (target[name] - start[name]) * s
                       for name in target}
            self.send(current)
            self.spin_once(0.0)
            time.sleep(1.0 / HZ)

    def wait_until(self, target, tolerance=0.02, timeout=5.0):
        """等实际关节角接近 target（用于判断这段轨迹走完没有）。"""
        deadline = time.time() + timeout
        while time.time() < deadline:
            self.spin_once(0.05)
            if self.state is None:
                continue
            if all(abs(self.state.get(n, 0.0) - v) < tolerance
                   for n, v in target.items()):
                return True
        return False


def with_fingers(joint_q, fingers):
    """拼一条控制消息：6 臂 + 2 手指。"""
    target = {n: joint_q[n] for n in IK_JOINTS}
    target.update(fingers)
    return target


def servo_to(node, target, joints, chain, limits, fingers, q_ref, args):
    """闭环修正：位置 + 工具朝下，用实际关节角积分修正。"""
    q_start = dict(q_ref)
    prev_pos = None

    for it in range(args.servo_iters):
        actual = {n: node.state.get(n, 0.0) for n in ALL_JOINTS}
        actual_q = {n: actual[n] for n in IK_JOINTS}

        jac, res = numeric_jacobian(joints, chain, actual, actual_q,
                                    target, args.rot_weight)
        pos_err = norm(res[:3])
        tilt = norm(res[3:]) / max(args.rot_weight, 1e-9)
        LOGGER.info(f'  servo {it}: 位置误差 {pos_err * 1000:.1f} mm, '
                    f'倾斜 {math.degrees(tilt):.1f} deg')
        if pos_err < args.tol and tilt < args.rot_tol:
            break

        gain = args.servo_gain
        if prev_pos is not None and pos_err > prev_pos * 1.2:
            gain *= 0.3
        prev_pos = pos_err

        dq = dls_step(jac, res)
        for k, name in enumerate(IK_JOINTS):
            lo, hi = limits.get(name, (-math.pi, math.pi))
            lo = max(lo, q_start[name] - args.servo_max_offset)
            hi = min(hi, q_start[name] + args.servo_max_offset)
            q_ref[name] = min(max(q_ref[name] + gain * dq[k], lo), hi)

        node.move_to(with_fingers(q_ref, fingers), args.servo_sec, args.profile)
        deadline = time.time() + 0.2
        while time.time() < deadline:
            node.spin_once(0.05)


def run_case(node, case, joints, chain, limits, args):
    case_id = case['id']
    init_state = {n: float(case['joint_state'].get(n, 0.0)) for n in ALL_JOINTS}
    fingers = {n: init_state[n] for n in FINGER_JOINTS}

    LOGGER.info(f'[CASE] {case_id} ({case.get("name", "")})')

    # 1) 等仿真状态
    if not node.wait_state(args.state_timeout):
        raise RuntimeError('没有收到 /joint_states')

    # 2) 回初始关节角
    init_target = with_fingers(init_state, fingers)
    node.move_to(init_target, args.reset_sec, args.profile)
    node.wait_until(init_target, timeout=args.settle_sec)

    # 3) 目标点：默认玩具中心 + z_offset
    _, toy_base = toy_in_base(case)
    target = [toy_base[0], toy_base[1], toy_base[2] + args.z_offset]
    pre_target = [target[0], target[1], target[2] + args.pre_height]
    LOGGER.info(f'  target(base) = [{target[0]:.4f}, {target[1]:.4f}, {target[2]:.4f}]')
    LOGGER.info(f'  pre(base)    = [{pre_target[0]:.4f}, {pre_target[1]:.4f}, {pre_target[2]:.4f}]')

    init_q = {n: init_state[n] for n in IK_JOINTS}

    # 4) 上方预置点 IK：工具 z 轴朝下
    q_pre, err_pre, tilt_pre = solve_ik(
        joints, chain, init_state, pre_target, limits, init_q, make_seeds(init_q),
        rot_weight=args.rot_weight)
    LOGGER.info(f'  pre IK: 位置 {err_pre * 1000:.2f} mm, '
                f'倾斜 {math.degrees(tilt_pre):.2f} deg')

    # 5) 走到预置点并闭环
    node.move_to(with_fingers(q_pre, fingers), args.move_sec, args.profile)
    node.wait_until(with_fingers(q_pre, fingers), timeout=args.settle_sec)

    actual_move = {n: node.state.get(n, 0.0) for n in ALL_JOINTS}
    _, t_move = q2.fk(joints, chain, actual_move)
    move_err = norm([pre_target[i] - t_move[i] for i in range(3)])
    if move_err > args.move_tol:
        LOGGER.warn(f'[WARN] 未到预置点（{move_err * 1000:.0f} mm），跳过伺服')
    else:
        servo_to(node, pre_target, joints, chain, limits, fingers, dict(q_pre), args)

    # 6) 从预置点垂直下落到触碰点，工具保持朝下
    q_touch, err_touch, tilt_touch = solve_ik(
        joints, chain, init_state, target, limits, q_pre, make_seeds(q_pre),
        rot_weight=args.rot_weight)
    LOGGER.info(f'  touch IK: 位置 {err_touch * 1000:.2f} mm, '
                f'倾斜 {math.degrees(tilt_touch):.2f} deg')

    node.move_to(with_fingers(q_touch, fingers), args.descend_sec, args.profile)
    node.wait_until(with_fingers(q_touch, fingers), timeout=args.settle_sec)

    actual_move = {n: node.state.get(n, 0.0) for n in ALL_JOINTS}
    _, t_move = q2.fk(joints, chain, actual_move)
    move_err = norm([target[i] - t_move[i] for i in range(3)])
    if move_err > args.move_tol:
        LOGGER.warn(f'[WARN] 未到触碰点（{move_err * 1000:.0f} mm），跳过伺服')
    else:
        servo_to(node, target, joints, chain, limits, fingers, dict(q_touch), args)

    # 7) 第三个玩具到位后闭合夹爪，留 2 mm
    close_match = (case.get('name') == args.close_on or case_id == args.close_on)
    if args.close_third and close_match:
        close_angle = math.asin(min(1.0, args.finger_gap / (2.0 * FINGER_LENGTH)))
        closed = {n: close_angle for n in FINGER_JOINTS}
        node.move_to(with_fingers(q_touch, closed), args.close_sec, args.profile)
        fingers = closed

    # 8) 保持并读实际值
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
    tilt = math.degrees(norm(rotvec_between(tool_z(R_link), TOOL_DOWN)))
    LOGGER.info(f'  TCP 与玩具中心距离 = {dist * 1000:.1f} mm, 最终倾斜 {tilt:.1f} deg')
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
    parser.add_argument('--descend-sec', type=float, default=5.0)
    parser.add_argument('--pre-height', type=float, default=0.10,
                        help='预置点比触碰点高多少（米）')
    parser.add_argument('--hold-sec', type=float, default=1.5)
    parser.add_argument('--settle-sec', type=float, default=4.0)
    parser.add_argument('--profile', default='trapezoid',
                        choices=['linear', 'quintic', 'trapezoid'])
    parser.add_argument('--servo-iters', type=int, default=6)
    parser.add_argument('--servo-sec', type=float, default=1.0)
    parser.add_argument('--servo-gain', type=float, default=0.5)
    parser.add_argument('--rot-weight', type=float, default=0.3)
    parser.add_argument('--rot-tol', type=float, default=0.03)
    parser.add_argument('--servo-max-offset', type=float, default=0.35,
                        help='q_ref 相对 IK 解的最大偏移（弧度），防止积分饱和')
    parser.add_argument('--tol', type=float, default=0.005)
    parser.add_argument('--move-tol', type=float, default=0.10,
                        help='轨迹走完后允许的 TCP 误差；超过则跳过伺服')

    parser.add_argument('--state-timeout', type=float, default=STATE_TIMEOUT,
                        help='等 /joint_states 的超时（秒）')
    parser.add_argument('--close-on', default='soft_toy',
                        help='哪个玩具到位后闭合夹爪（按 name 或 id 匹配）')
    parser.add_argument('--close-third', dest='close_third', action='store_true',
                        default=True, help='第三个玩具到位后闭合夹爪（默认开）')
    parser.add_argument('--no-close-third', dest='close_third', action='store_false')
    parser.add_argument('--close-sec', type=float, default=1.0)
    parser.add_argument('--finger-gap', type=float, default=0.002,
                        help='第三个玩具闭合后保留的指尖间距（米）')

    args = parser.parse_args()

    # 读全部测例；--only 只用于调试单个玩具
    cases = load_cases(args.input_dir)
    if args.only:
        cases = [c for c in cases if c.get('id') == args.only]
    if not cases:
        LOGGER.error(f'[ERROR] {args.input_dir} 下没有匹配的 q3*.jsonl')
        return 1

    joints = q2.load_joints(DEFAULT_URDF)
    chain = q2.build_chain(joints)
    limits = load_limits(DEFAULT_URDF)

    # --dry-run：只打印目标点与 IK，不发任何控制消息
    if args.dry_run:
        for case in cases:
            _, t_toy_base = toy_in_base(case)
            target = [t_toy_base[0], t_toy_base[1], t_toy_base[2] + args.z_offset]
            LOGGER.info(f'[CASE] {case["id"]} ({case.get("name", "")})')
            LOGGER.info(f'  toy(base)    = [{t_toy_base[0]:.4f}, {t_toy_base[1]:.4f}, '
                  f'{t_toy_base[2]:.4f}]')
            LOGGER.info(f'  target(base) = [{target[0]:.4f}, {target[1]:.4f}, '
                  f'{target[2]:.4f}]  (z_offset={args.z_offset:+.3f})')

            pre_target = [target[0], target[1], target[2] + args.pre_height]
            init_state = {n: float(case['joint_state'].get(n, 0.0))
                          for n in ALL_JOINTS}
            init_q = {n: init_state[n] for n in IK_JOINTS}

            q_pre, e1, t1 = solve_ik(joints, chain, init_state, pre_target,
                                     limits, init_q, make_seeds(init_q),
                                     rot_weight=args.rot_weight)
            q_touch, e2, t2 = solve_ik(joints, chain, init_state, target,
                                       limits, q_pre, make_seeds(q_pre),
                                       rot_weight=args.rot_weight)
            LOGGER.info(f'  pre IK:   位置 {e1 * 1000:.2f} mm, 倾斜 {math.degrees(t1):.2f} deg')
            LOGGER.info('            q = ' + ', '.join(f'{n}={q_pre[n]:.2f}' for n in IK_JOINTS))
            LOGGER.info(f'  touch IK: 位置 {e2 * 1000:.2f} mm, 倾斜 {math.degrees(t2):.2f} deg')
            LOGGER.info('            q = ' + ', '.join(f'{n}={q_touch[n]:.2f}' for n in IK_JOINTS))
        return 0

    # 真正执行：初始化节点，逐个测例“复位 -> IK -> 轨迹 -> 伺服 -> 写答案”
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
                LOGGER.error(f'[ERROR] {case.get("id")}: {exc!r}')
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
        LOGGER.info(f'[DONE] {len(answers)} 个测例 -> {out_path}')

    LOGGER.info(f'[DONE] 完成 {len(answers)} 个，失败 {failed} 个')
    return 0 if failed == 0 else 1


if __name__ == '__main__':
    sys.exit(main())