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
import threading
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


def _tee_stderr(path):
    """在文件描述符层面复制 stderr，ROS logger 的输出也能写进日志文件。"""
    os.makedirs(os.path.dirname(path), exist_ok=True)
    log_file = open(path, 'w', encoding='utf-8', buffering=1)

    original_fd = os.dup(2)
    read_fd, write_fd = os.pipe()
    os.dup2(write_fd, 2)
    os.close(write_fd)

    def pump():
        while True:
            try:
                data = os.read(read_fd, 4096)
            except OSError:
                break
            if not data:
                break
            os.write(original_fd, data)
            log_file.write(data.decode('utf-8', 'replace'))
            log_file.flush()

    threading.Thread(target=pump, daemon=True).start()
    return log_file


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


def load_case_params(spec):
    """解析按测例覆盖参数：JSON 字符串或 JSON 文件路径。"""
    if not spec:
        return {}
    if os.path.exists(spec):
        with open(spec, encoding='utf-8') as fin:
            return json.load(fin)
    return json.loads(spec)


def case_override(case, params):
    """按 id 或 name 查覆盖参数。"""
    return params.get(case.get('id')) or params.get(case.get('name')) or {}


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
    """给定整机状态和 6 个臂关节，返回 (TCP 位置, R)。"""
    state = dict(full_state)
    state.update(arm_q)
    R, t = q2.fk(joints, chain, state)
    return list(t), R


def numeric_jacobian(joints, chain, full_state, q, active=None):
    """3xN 数值雅可比：d(TCP)/dq，active 指定参与优化的关节。"""
    active = active or IK_JOINTS
    # 当前 TCP 位置作为基准
    p0, _ = arm_fk(joints, chain, full_state, q)
    jac = [[0.0] * len(active) for _ in range(3)]
    eps = IK_EPS

    # 第 k 列 = TCP 对第 k 个关节的偏导
    for k, name in enumerate(active):
        bumped = dict(q)
        bumped[name] += eps
        p1, _ = arm_fk(joints, chain, full_state, bumped)
        for i in range(3):
            jac[i][k] = (p1[i] - p0[i]) / eps
    return jac, p0


def solve_linear(A, b):
    """3x3 线性方程组，列主元高斯消元。"""
    n = len(b)
    # 增广矩阵 [A | b]
    M = [list(A[i]) + [b[i]] for i in range(n)]

    # 前向消元：每列选绝对值最大的行做主元，避免除零/放大误差
    for col in range(n):
        pivot = max(range(col, n), key=lambda r: abs(M[r][col]))
        M[col], M[pivot] = M[pivot], M[col]
        for row in range(col + 1, n):
            factor = M[row][col] / M[col][col]
            for k in range(col, n + 1):
                M[row][k] -= factor * M[col][k]

    # 回代
    x = [0.0] * n
    for row in range(n - 1, -1, -1):
        s = M[row][n] - sum(M[row][k] * x[k] for k in range(row + 1, n))
        x[row] = s / M[row][row]
    return x


def dls_step(jac, err):
    """阻尼最小二乘一步：dq = J^T (J J^T + λ²I)^-1 e，返回增量。"""
    # 阻尼项：J 接近奇异时抑制 dq 爆炸
    lam = IK_DAMPING
    A = [[sum(jac[i][k] * jac[j][k] for k in range(len(jac[0])))
          + (lam if i == j else 0.0) for j in range(3)] for i in range(3)]

    # 先解 (J J^T + λI) y = e，再 dq = J^T y
    y = solve_linear(A, err)
    dq = [sum(jac[i][k] * y[i] for i in range(3)) for k in range(len(jac[0]))]

    # 单步限幅，避免一次转动过大
    step = max(abs(v) for v in dq)
    if step > IK_MAX_STEP:
        dq = [v * IK_MAX_STEP / step for v in dq]
    return dq


def make_seeds(init_q):
    """初始解 + 升降/俯仰/joint1/joint2 偏置，避免陷入局部极小。"""
    seeds = [dict(init_q)]

    # 升降：多给几个高度，让 IK 自己决定要不要用
    for lift in (0.10, 0.20, 0.30):
        seed = dict(init_q)
        seed[LIFT_JOINT] = lift
        seeds.append(seed)

    # joint1 是“绕臂轴转”，多给几个相差较大的起点，覆盖不同解分支
    for j1 in (-2.5, -1.5, -0.5, 0.5, 1.5, 2.5):
        seed = dict(init_q)
        seed['joint1'] = j1
        seeds.append(seed)
    for j2 in (0.0, 0.8, 1.6):
        seed = dict(init_q)
        seed['joint2'] = j2
        seeds.append(seed)
    return seeds


def solve_ik(joints, chain, full_state, target, limits, init_q, seeds, iters=250,
             fixed=None):
    """位置 IK，多起点，返回 (q, 位置误差)；fixed 中的关节保持不动。"""
    fixed = fixed or {}
    active = [name for name in IK_JOINTS if name not in fixed]
    best = None
    for seed in seeds:
        q = {name: seed[name] for name in IK_JOINTS}
        q.update(fixed)

        # 从该起点迭代：算误差 -> 求 dq -> 限位更新
        for _ in range(iters):
            jac, p = numeric_jacobian(joints, chain, full_state, q, active)
            err = [target[i] - p[i] for i in range(3)]
            if norm(err) < 1e-4:
                break

            dq = dls_step(jac, err)
            for k, name in enumerate(active):
                lo, hi = limits.get(name, (-math.pi, math.pi))
                q[name] = min(max(q[name] + dq[k], lo), hi)

        # 该起点的最终误差；再加一点“关节行程”权重，避免舍近求远
        p, _ = arm_fk(joints, chain, full_state, q)
        err = norm([target[i] - p[i] for i in range(3)])
        travel = sum(abs(q[n] - init_q[n]) for n in ARM_JOINTS)
        travel += IK_LIFT_WEIGHT * abs(q[LIFT_JOINT] - init_q[LIFT_JOINT])
        cost = err + IK_TRAVEL_WEIGHT * travel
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


def servo_to(node, target, joints, chain, limits, fingers, q_ref, args, fixed=None):
    """闭环修正：读实际关节角，算 TCP 误差，积分修正目标。"""
    # 仿照“积分控制”：每轮把 dq 累加到 q_ref，直到实际 TCP 足够接近目标
    fixed = fixed or {}
    active = [name for name in IK_JOINTS if name not in fixed]
    q_start = dict(q_ref)
    prev_dist = None

    for it in range(args.servo_iters):
        actual = {n: node.state.get(n, 0.0) for n in ALL_JOINTS}
        actual_q = {n: actual[n] for n in IK_JOINTS}

        # 用实际关节角算当前 TCP，误差才是“真实误差”
        jac, p = numeric_jacobian(joints, chain, actual, actual_q, active)
        err = [target[i] - p[i] for i in range(3)]
        dist = norm(err)
        LOGGER.info(f'  servo {it}: TCP 误差 = {dist * 1000:.1f} mm')
        if dist < args.tol:
            break

        # 误差反而变大：说明这一步迈过头/被卡住，减小增益，避免积分饱和
        gain = args.servo_gain
        if prev_dist is not None and dist > prev_dist * 1.2:
            gain *= 0.3
        prev_dist = dist

        dq = dls_step(jac, err)
        for k, name in enumerate(active):
            lo, hi = limits.get(name, (-math.pi, math.pi))
            # 相对初始解的偏移限幅：允许补偿静差，但不允许一路累加到失控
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

    # 2) 回到输入给的初始关节角
    # 回初始位时只复位机械臂和夹爪，升降保持上一次的高度
    init_target = {n: init_state[n] for n in ARM_JOINTS}
    init_target.update(fingers)
    node.move_to(init_target, args.reset_sec, args.profile)
    node.wait_until(init_target, timeout=args.settle_sec)

    # 3) 目标点 = 玩具中心在底盘系下的位置 + 抬高量；允许按测例覆盖
    override = case_override(case, args.case_params)
    z_offset = override.get('z_offset', args.z_offset)
    lift = override.get('lift', args.lift)

    _, toy_base = toy_in_base(case)
    target = [toy_base[0], toy_base[1], toy_base[2] + z_offset]
    LOGGER.info(f'  target(base) = [{target[0]:.4f}, {target[1]:.4f}, {target[2]:.4f}]')

    # 4) 位置 IK（只用 6 个臂关节）
    fixed = {n: init_state[n] for n in args.fixed_joints if n in IK_JOINTS}
    if lift is not None:
        fixed[LIFT_JOINT] = lift
    init_q = {n: init_state[n] for n in IK_JOINTS}
    q_goal, err = solve_ik(joints, chain, init_state, target, limits,
                           init_q, make_seeds(init_q), fixed=fixed)
    LOGGER.info(f'  IK err = {err * 1000:.2f} mm, q = ' +
          ', '.join(f'{n}={q_goal[n]:.2f}' for n in IK_JOINTS))

    # 5) 需要抬升降时，先把升降单独走到位，再动机械臂
    if args.lift_first:
        actual_lift = node.state.get(LIFT_JOINT, 0.0)
        if abs(q_goal[LIFT_JOINT] - actual_lift) > 0.005:
            lift_only = {n: node.state.get(n, 0.0) for n in IK_JOINTS}
            lift_only[LIFT_JOINT] = q_goal[LIFT_JOINT]
            LOGGER.info(f'  [LIFT] 先把升降从 {actual_lift:.3f} 抬到 '
                        f'{q_goal[LIFT_JOINT]:.3f} ...')
            node.move_to(with_fingers(lift_only, fingers), args.lift_sec, args.profile)
            node.wait_until(with_fingers(lift_only, fingers), timeout=args.settle_sec)

    # 6) 发布机械臂轨迹，走到 IK 解
    node.move_to(with_fingers(q_goal, fingers), args.move_sec, args.profile)
    node.wait_until(with_fingers(q_goal, fingers), timeout=args.settle_sec)

    # 6) 闭环修正前先检查轨迹是否真的走到了；没到就跳过，避免硬推
    actual_move = {n: node.state.get(n, 0.0) for n in ALL_JOINTS}
    _, t_move = q2.fk(joints, chain, actual_move)
    move_err = norm([target[i] - t_move[i] for i in range(3)])

    if move_err > args.move_tol:
        LOGGER.warn(f'[WARN] 轨迹未到位（离目标 {move_err * 1000:.0f} mm），'
                    f'跳过伺服修正以免推挤机器人')
    else:
        q_ref = dict(q_goal)
        servo_to(node, target, joints, chain, limits, fingers, q_ref, args, fixed)

    # 6.5) 第三个玩具（soft_toy）：确认到位后合上夹爪
    close_match = (case.get('name') == args.close_on or case_id == args.close_on)
    if args.close_third and close_match:
        LOGGER.info(f'  [GRIP] 已到达目标，夹爪留 {args.finger_gap * 1000:.1f} mm 间距 ...')
        # 指尖间距 ≈ 2 * L * sin(q)，L 取 0.1 m；反解出需要的关节角
        close_angle = math.asin(min(1.0, args.finger_gap / (2.0 * FINGER_LENGTH)))
        closed = {n: close_angle for n in FINGER_JOINTS}
        node.move_to(with_fingers(q_ref, closed), args.close_sec, args.profile)
        fingers = closed

    # 7) 保持 1.5 秒，让机械臂稳定
    hold_until = time.time() + args.hold_sec
    while time.time() < hold_until:
        node.spin_once(0.05)

    # 8) 答案必须用“实际”关节角，而不是发出去的指令
    actual = {n: node.state.get(n, 0.0) for n in ALL_JOINTS}

    # 9) objects_link 在基座系的位姿；再求玩具在 objects_link 中的位姿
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
    dist_target = norm([t_link[i] - target[i] for i in range(3)])
    LOGGER.info(f'  TCP 与玩具距离 = {dist * 1000:.1f} mm')
    if dist_target > 2.0 * args.tol:
        LOGGER.warn(f'[WARN] TCP 未收敛，离目标 {dist_target * 1000:.1f} mm')
    return answer


def main():
    parser = argparse.ArgumentParser(description='八界杯初赛 题目三：Isaac Sim 触碰玩具')
    parser.add_argument('--input-dir', default=DEFAULT_INPUT_DIR)
    parser.add_argument('--output-dir', default=DEFAULT_OUTPUT_DIR)
    parser.add_argument('--only', default=None)
    parser.add_argument('--z-offset', type=float, default=0.03)
    parser.add_argument('--lift', type=float, default=0.10,
                        help='固定升降高度（米）；默认 0.10')
    parser.add_argument('--fixed-joints', default='joint6',
                        help='固定不参与 IK 的关节，逗号分隔；默认 joint6')
    parser.add_argument('--lift-first', dest='lift_first', action='store_true',
                        default=True, help='先抬升降，再动机械臂（默认开）')
    parser.add_argument('--no-lift-first', dest='lift_first', action='store_false')
    parser.add_argument('--lift-sec', type=float, default=3.0,
                        help='单独抬升降的时长（秒）')
    parser.add_argument('--case-params', default=None,
                        help='按测例覆盖参数（JSON 字符串或文件），'
                             '如 {"touch_toy_1": {"lift": 0.1, "z_offset": 0.03}}')
    parser.add_argument('--dry-run', action='store_true')
    parser.add_argument('--reset-sec', type=float, default=4.0)
    parser.add_argument('--move-sec', type=float, default=6.0)
    parser.add_argument('--hold-sec', type=float, default=1.5)
    parser.add_argument('--settle-sec', type=float, default=4.0)
    parser.add_argument('--profile', default='trapezoid',
                        choices=['linear', 'quintic', 'trapezoid'])
    parser.add_argument('--servo-iters', type=int, default=6)
    parser.add_argument('--servo-sec', type=float, default=1.0)
    parser.add_argument('--servo-gain', type=float, default=0.5)
    parser.add_argument('--servo-max-offset', type=float, default=0.35,
                        help='q_ref 相对 IK 解的最大偏移（弧度），防止积分饱和')
    parser.add_argument('--tol', type=float, default=0.005)
    parser.add_argument('--move-tol', type=float, default=0.10,
                        help='轨迹走完后允许的 TCP 误差；超过则跳过伺服')

    parser.add_argument('--log-file', default=os.path.join(BASE_DIR, 'assets', 'q3_run.log'),
                        help='运行日志路径；传空字符串则不写文件')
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
    args.case_params = load_case_params(args.case_params)
    args.fixed_joints = [n.strip() for n in args.fixed_joints.split(',') if n.strip()]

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
            override = case_override(case, args.case_params)
            z_offset = override.get('z_offset', args.z_offset)
            lift = override.get('lift', args.lift)

            _, t_toy_base = toy_in_base(case)
            target = [t_toy_base[0], t_toy_base[1], t_toy_base[2] + z_offset]
            LOGGER.info(f'[CASE] {case["id"]} ({case.get("name", "")})')
            LOGGER.info(f'  toy(base)    = [{t_toy_base[0]:.4f}, {t_toy_base[1]:.4f}, '
                  f'{t_toy_base[2]:.4f}]')
            LOGGER.info(f'  target(base) = [{target[0]:.4f}, {target[1]:.4f}, '
                  f'{target[2]:.4f}]  (z_offset={z_offset:+.3f}, lift={lift})')

            init_state = {n: float(case['joint_state'].get(n, 0.0))
                          for n in ALL_JOINTS}
            fixed = {n: init_state[n] for n in args.fixed_joints if n in IK_JOINTS}
            if lift is not None:
                fixed[LIFT_JOINT] = lift
            init_q = {n: init_state[n] for n in IK_JOINTS}
            q_goal, err = solve_ik(joints, chain, init_state, target, limits,
                                   init_q, make_seeds(init_q), fixed=fixed)
            LOGGER.info(f'  IK err = {err * 1000:.2f} mm, q = ' +
                  ', '.join(f'{n}={q_goal[n]:.2f}' for n in IK_JOINTS))
        return 0

    # 真正执行：初始化节点，逐个测例“复位 -> IK -> 轨迹 -> 伺服 -> 写答案”
    # 日志同时写终端和文件，失败的 traceback/ERROR 也会落盘
    log_handle = None
    if not args.dry_run and args.log_file:
        log_handle = _tee_stderr(args.log_file)

    # 先清空旧答案：本次如果全部失败，不能留下上一次的成功结果
    os.makedirs(args.output_dir, exist_ok=True)
    out_path = os.path.join(args.output_dir, 'q3_demo_output.jsonl')
    open(out_path, 'w').close()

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
        with open(out_path, 'w') as fout:
            for answer in answers:
                fout.write(json.dumps(answer) + '\n')
        LOGGER.info(f'[DONE] {len(answers)} 个测例 -> {out_path}')

    LOGGER.info(f'[DONE] 完成 {len(answers)} 个，失败 {failed} 个')
    if log_handle is not None:
        log_handle.flush()
        time.sleep(0.1)   # 等 tee 线程把最后几行写完
    return 0 if failed == 0 else 1


if __name__ == '__main__':
    sys.exit(main())