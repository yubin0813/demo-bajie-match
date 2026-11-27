"""题目三：在 Isaac Sim 中触碰玩具。

整体流程：
    读 q3*.jsonl（玩具世界位姿）
      -> 换算到基座系（toy_in_base）
      -> 解析雅可比 IK 求 升降 + 6 个臂关节（solve_ik）
      -> 50 Hz 五次/梯形插值发布目标角（move_to）
      -> 逐步下探，读到接触（力矩/下沉停滞）就停
      -> 用接触瞬间的实际关节角做 FK，写 answers/q3_demo_output.jsonl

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
IK_DAMPING = 1e-4         # 阻尼最小二乘的 λ²
IK_MAX_STEP = 0.2         # 单次迭代最大关节增量（弧度）
IK_TRAVEL_WEIGHT = 0.01   # 多解时对关节行程的惩罚权重
IK_LIFT_WEIGHT = 2.0      # 升降 1 米折算成多少弧度的行程
# 夹爪接近方向：objects_link 的 +X（object_joint 转了 -90°），要求竖直朝下
TOOL_DOWN = [0.0, 0.0, -1.0]
IK_ROT_WEIGHT = 0.10      # 1 弧度姿态误差折算成多少米，和位置误差同量纲
IK_ROT_TOL = 0.002        # 姿态收敛阈值（旋转向量长度，即弧度），约 0.11°
IK_YAW_WEIGHT = 0.20      # joint1 偏离目标方位角的惩罚（米/弧度）
# 离地/桌面间隙：连杆原点、夹爪指根和指尖都要高于这个高度
GROUND_MARGIN = 0.02      # 米
GROUND_WEIGHT = 10.0      # 低于间隙时，每米折成多少米代价（强惩罚）
GROUND_LINKS = ['arm1_link', 'arm2_link', 'arm3_link', 'arm4_link',
                'arm5_link', 'arm6_link', 'gripper_link', 'objects_link']
GROUND_FINGERS = ['gripper_left_link', 'gripper_right_link']

# URDF 里 origin.rpy 与关节轴不随关节角变化，缓存成常量，
# 避免每次 FK 都重算 3 个旋转矩阵（解析雅可比每次迭代都要一次 FK）。
_CONST_CACHE = {}
_CHAIN_CACHE = {}


def _joint_consts(joints):
    """{关节名: (安装旋转, 类型, origin.xyz, 轴)}，按 joints 对象缓存。"""
    entry = _CONST_CACHE.get(id(joints))
    if entry is not None and entry[0] is joints:
        return entry[1]
    consts = {name: (q2.rpy_to_R(*joint['rpy']), joint['type'],
                     joint['xyz'], joint['axis'])
              for name, joint in joints.items()}
    _CONST_CACHE[id(joints)] = (joints, consts)
    return consts


def _link_chain(joints, leaf):
    """base_footprint -> leaf 的关节链，按 (joints, leaf) 缓存。"""
    key = (id(joints), leaf)
    entry = _CHAIN_CACHE.get(key)
    if entry is not None and entry[0] is joints:
        return entry[1]
    chain = q2.build_chain(joints, leaf=leaf)
    _CHAIN_CACHE[key] = (joints, chain)
    return chain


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


def cross(a, b):
    """三维向量叉积。"""
    return [a[1] * b[2] - a[2] * b[1],
            a[2] * b[0] - a[0] * b[2],
            a[0] * b[1] - a[1] * b[0]]


def dot(a, b):
    return sum(a[i] * b[i] for i in range(3))


def tool_axis(R):
    """夹爪接近方向：objects_link 的 +X 轴。

    object_joint 的 rpy="0 -1.57 0" 把 objects_link 转了 -90°，
    它的 +X 才对应 gripper_link 的 +Z（法兰指向指尖的方向）；
    +Z 只是手指开合的侧向轴，不是接近方向。
    """
    return q2.mat_vec(R, [1.0, 0.0, 0.0])


def desired_R(target):
    """期望的工具姿态：x（接近方向）竖直朝下，z 指向目标方位。

    只约束“接近方向朝下”时 yaw 是自由的，joint6 绕工具轴的转动对残差
    没有贡献，雅可比那一列恒为 0，于是 joint6 永远不会动。把 z 也约束
    到径向，joint6 才真正参与：手指开合方向始终朝向玩具外侧。
    """
    a = math.atan2(target[1], target[0])
    radial = [math.cos(a), math.sin(a), 0.0]
    # 列向量：x=接近方向（朝下），z=径向，y=切向（手指开合方向）
    x = TOOL_DOWN
    z = radial
    y = cross(z, x)
    return [[x[0], y[0], z[0]],
            [x[1], y[1], z[1]],
            [x[2], y[2], z[2]]]


def R_to_rotvec(R):
    """旋转矩阵 -> 旋转向量（轴 × 角）。"""
    tr = R[0][0] + R[1][1] + R[2][2]
    c = max(-1.0, min(1.0, (tr - 1.0) / 2.0))
    theta = math.acos(c)
    if theta < 1e-9:
        return [0.0, 0.0, 0.0]
    s = math.sin(theta)
    if abs(s) < 1e-6:
        # 接近 180°：sin 接近 0，通用公式除以 2s 会失稳。
        # 用 R = 2 k k^T - I 恢复轴：k_i = sqrt((R_ii+1)/2)，
        # k_i k_j = (R_ij+R_ji)/4。取对角元最大的一项定符号，其余由它反推。
        xx = max(0.0, (R[0][0] + 1.0) / 2.0)
        yy = max(0.0, (R[1][1] + 1.0) / 2.0)
        zz = max(0.0, (R[2][2] + 1.0) / 2.0)
        if xx >= yy and xx >= zz:
            k = math.sqrt(xx)
            axis = [k, (R[0][1] + R[1][0]) / (4.0 * k),
                    (R[0][2] + R[2][0]) / (4.0 * k)]
        elif yy >= zz:
            k = math.sqrt(yy)
            axis = [(R[0][1] + R[1][0]) / (4.0 * k), k,
                    (R[1][2] + R[2][1]) / (4.0 * k)]
        else:
            k = math.sqrt(zz)
            axis = [(R[0][2] + R[2][0]) / (4.0 * k),
                    (R[1][2] + R[2][1]) / (4.0 * k), k]
        n = math.sqrt(sum(v * v for v in axis))
        if n < 1e-9:
            return [0.0, 0.0, 0.0]
        return [v / n * theta for v in axis]
    axis = [(R[2][1] - R[1][2]) / (2.0 * s),
            (R[0][2] - R[2][0]) / (2.0 * s),
            (R[1][0] - R[0][1]) / (2.0 * s)]
    return [v * theta for v in axis]


def rot_residual(R, target):
    """完整姿态误差（3 维）：当前工具系 -> 期望工具系的旋转向量。"""
    R_des = desired_R(target)
    R_des_inv = q2.invert(R_des, [0.0, 0.0, 0.0])[0]
    R_err = q2.mat_mul(R_des_inv, R)
    e = R_to_rotvec(R_err)
    return [-v for v in e], tool_axis(R)


def tilt_deg(R):
    """当前接近方向与竖直向下的夹角（度）。"""
    z = tool_axis(R)
    return math.degrees(math.acos(max(-1.0, min(1.0, dot(z, TOOL_DOWN)))))


def right_jac_inv(phi):
    """SO(3) 右雅可比的逆 J_r^-1(phi)，用于 d(log R)/dq。

    旋转残差是对数映射，误差大时 d(rotvec)/dq 并不等于角速度本身，
    还要乘 J_r^-1；少了它，大角度下迭代方向会偏（实测可差 0.4）。
    """
    theta = math.sqrt(sum(v * v for v in phi))
    I = [[1.0 if i == j else 0.0 for j in range(3)] for i in range(3)]
    if theta < 1e-8:
        # 小角度：J_r^-1 ≈ I + 0.5 [phi]×
        K = [[0.0, -phi[2], phi[1]],
             [phi[2], 0.0, -phi[0]],
             [-phi[1], phi[0], 0.0]]
        return [[I[i][j] + 0.5 * K[i][j] for j in range(3)]
                for i in range(3)]

    K = [[0.0, -phi[2], phi[1]],
         [phi[2], 0.0, -phi[0]],
         [-phi[1], phi[0], 0.0]]
    K2 = q2.mat_mul(K, K)
    c = (1.0 - theta * math.sin(theta)
         / (2.0 * (1.0 - math.cos(theta)))) / (theta * theta)
    return [[I[i][j] + 0.5 * K[i][j] + c * K2[i][j] for j in range(3)]
            for i in range(3)]


def fk_frames(joints, chain, joint_state):
    """一次 FK，同时记录每个关节在基座系的原点/轴，供解析雅可比用。"""
    consts = _joint_consts(joints)
    R = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]
    t = [0.0, 0.0, 0.0]
    frames = {}

    for name in chain:
        R_fixed, jtype, xyz, axis_local = consts[name]
        delta = q2.mat_vec(R, xyz)
        t = [t[i] + delta[i] for i in range(3)]
        R = q2.mat_mul(R, R_fixed)

        axis = q2.mat_vec(R, axis_local)
        value = joint_state.get(name, 0.0)
        if jtype == 'prismatic':
            t = [t[i] + axis[i] * value for i in range(3)]
        elif jtype in ('revolute', 'continuous'):
            R = q2.mat_mul(R, q2.axis_angle_R(axis_local, value))
        frames[name] = (list(t), axis, jtype)   # 原点在关节运动之前

    return R, t, frames


def analytic_jacobian(joints, chain, full_state, q, target, active=None):
    """6xN 解析雅可比：前 3 行 dTCP/dq，后 3 行 d(姿态误差)/dq。

    每次迭代只做 1 次 FK（数值差分要做 1+N 次）；旋转行用
        d(e_rot)/dq = -J_r^-1(delta) · R^T · J_w
    其中 delta = rotvec(R_des^T R)，e_rot = -delta。
    """
    active = active or IK_JOINTS
    st = dict(full_state)
    st.update(q)
    R, p, frames = fk_frames(joints, chain, st)

    e_rot, _ = rot_residual(R, target)
    delta = [-v for v in e_rot]
    Jr_inv = right_jac_inv(delta)
    R_T = [[R[j][i] for j in range(3)] for i in range(3)]

    jac = [[0.0] * len(active) for _ in range(6)]
    for k, name in enumerate(active):
        p_joint, axis, jtype = frames[name]
        if jtype == 'prismatic':
            v = axis
            w = [0.0, 0.0, 0.0]
        else:
            v = cross(axis, [p[i] - p_joint[i] for i in range(3)])
            w = axis
        # 旋转误差在期望工具系里，先转到当前工具系再乘 J_r^-1
        w_tool = [sum(R_T[i][j] * w[j] for j in range(3)) for i in range(3)]
        rot = [-sum(Jr_inv[i][j] * w_tool[j] for j in range(3))
               for i in range(3)]
        for i in range(3):
            jac[i][k] = v[i]
            jac[3 + i][k] = rot[i]

    return jac, p, R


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
    lam = IK_DAMPING
    n = len(err)
    A = [[sum(jac[i][k] * jac[j][k] for k in range(len(jac[0])))
          + (lam if i == j else 0.0) for j in range(n)] for i in range(n)]

    y = solve_linear(A, err)
    dq = [sum(jac[i][k] * y[i] for i in range(n)) for k in range(len(jac[0]))]

    # 单步限幅，避免一次转动过大
    step = max(abs(v) for v in dq)
    if step > IK_MAX_STEP:
        dq = [v * IK_MAX_STEP / step for v in dq]
    return dq


def make_seeds(init_q, azimuth=0.0):
    """多起点：初始解 + 升降偏置 + joint1 对准方位角 + joint2 偏置。

    joint1 就是绕竖直轴的“伸手”角，最优解一定在方位角附近；只把起点放在
    方位角 ±0.5 rad 内，比原来固定撒 ±2.5 rad 少一半分支，也不会选到
    joint1 绕到背后的镜像解（那类解的 yaw 惩罚很大，本来也不会被选中）。
    """
    seeds = [dict(init_q)]

    # 升降：多给几个高度，让 IK 自己决定要不要用
    for lift in (0.10, 0.20, 0.30):
        seed = dict(init_q)
        seed[LIFT_JOINT] = lift
        seeds.append(seed)

    # joint1 对准目标方位；±0.5 rad 覆盖相邻局部极小
    for d1 in (0.0, -0.5, 0.5):
        seed = dict(init_q)
        seed['joint1'] = azimuth + d1
        seeds.append(seed)

    # joint2 偏置：输入初始位是折叠的，换两个“展开”起点更容易收敛
    for j2 in (0.0, 0.8):
        seed = dict(init_q)
        seed['joint2'] = j2
        seeds.append(seed)
    return seeds


def lowest_link_z(joints, full_state, q):
    """所有关键连杆/指尖采样点的最低高度（米）。"""
    st = dict(full_state)
    st.update(q)
    zs = []
    for link in GROUND_LINKS:
        _, t = q2.fk(joints, _link_chain(joints, link), st)
        zs.append(t[2])
    # 指尖：手指连杆沿自身 x 方向伸出约 6~8 cm，两个采样点都查
    for link in GROUND_FINGERS:
        R, t = q2.fk(joints, _link_chain(joints, link), st)
        for dx in (0.06, 0.08):
            p = [t[i] + q2.mat_vec(R, [dx, 0.0, 0.0])[i] for i in range(3)]
            zs.append(p[2])
    return min(zs)


def solve_ik(joints, chain, full_state, target, limits, init_q, seeds, iters=150,
             fixed=None):
    """6 维 IK（位置 + 完整姿态：z 朝下、x 指向目标方位），多起点。

    返回 (q, 位置误差, 倾斜角)；fixed 中的关节保持不动。
    """
    fixed = fixed or {}
    active = [name for name in IK_JOINTS if name not in fixed]
    best = None
    for seed in seeds:
        q = {name: seed[name] for name in IK_JOINTS}
        q.update(fixed)

        for _ in range(iters):
            jac, p, R = analytic_jacobian(joints, chain, full_state, q, target,
                                          active)
            err_pos = [target[i] - p[i] for i in range(3)]
            e_rot, _ = rot_residual(R, target)
            rot_err = norm(e_rot)
            if norm(err_pos) < 1e-4 and rot_err < IK_ROT_TOL:
                break

            # 位置误差（米）+ 姿态误差（弧度折算成米），一起进 DLS。
            # 注意：姿态雅可比是 d(e_rot)/dq，Gauss-Newton 要取负号，
            # 否则会朝“反方向”转，越转越歪。
            err = err_pos + [-IK_ROT_WEIGHT * v for v in e_rot]
            dq = dls_step(jac, err)
            for k, name in enumerate(active):
                lo, hi = limits.get(name, (-math.pi, math.pi))
                q[name] = min(max(q[name] + dq[k], lo), hi)

        p, R = arm_fk(joints, chain, full_state, q)
        err = norm([target[i] - p[i] for i in range(3)])
        e_rot, _ = rot_residual(R, target)
        rot_err = norm(e_rot)
        tilt = tilt_deg(R)
        travel = sum(abs(q[n] - init_q[n]) for n in ARM_JOINTS)
        travel += IK_LIFT_WEIGHT * abs(q[LIFT_JOINT] - init_q[LIFT_JOINT])
        # joint1 应朝目标方位角“伸手”。否则会出现 j1≈±π 的镜像解：
        # TCP 和姿态都对，但整条臂从背后绕过去，容易扫到机身。
        yaw_ref = math.atan2(target[1], target[0])
        yaw_err = (q['joint1'] - yaw_ref + math.pi) % (2.0 * math.pi) - math.pi
        # 离地/桌面间隙：低过 margin 的解按缺口线性重罚，避免腕部或指尖蹭地
        clear = lowest_link_z(joints, full_state, q)
        ground_pen = GROUND_WEIGHT * max(0.0, GROUND_MARGIN - clear)
        # 姿态不达标的解直接重罚，宁可多走一点也要竖直
        cost = (err + IK_ROT_WEIGHT * rot_err
                + IK_TRAVEL_WEIGHT * travel + IK_YAW_WEIGHT * abs(yaw_err)
                + ground_pen)
        if best is None or cost < best[0]:
            best = (cost, q, err, tilt)

    return best[1], best[2], best[3]


class Q3(Node):
    def __init__(self):
        super().__init__('q3')
        self.publisher_ = self.create_publisher(JointState, CTRL_TOPIC, 5)
        self.subscription_ = self.create_subscription(
            JointState, STATE_TOPIC, self.on_state, 10)
        self.state = None
        self.effort = {}

    def on_state(self, msg):
        # JointState 是“名字列表 + 位置列表”，转成 {关节名: 角度} 方便按名取
        self.state = {}
        self.effort = {}
        for i, (name, pos) in enumerate(zip(msg.name, msg.position)):
            self.state[name] = float(pos)
            if i < len(msg.effort):
                self.effort[name] = float(msg.effort[i])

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


def descend_to_contact(node, target, joints, chain, limits, fingers,
                       q_start, args, fixed=None, movable_toy=False):
    """从目标上方慢慢下探，检测到接触就停，再回退一点。

    不做固定抬高：目标就是输入给的玩具中心，但每步只下
    4 mm，读实际 /joint_states，发现 TCP 不再下降（被玩具顶住）或指力矩
    超阈值就立即停，然后回退 3 cm。返回（是否接触，接触瞬间的完整关节状态）。
    """
    fixed = fixed or {}
    # 先从高空转运，避免从折叠位直接伸向玩具时把玩具扫走
    az = math.atan2(target[1], target[0])
    transit = [args.transit_radius * math.cos(az),
               args.transit_radius * math.sin(az),
               args.transit_height]
    q_transit, err, _ = solve_ik(joints, chain, dict(node.state), transit,
                                 limits, q_start, make_seeds(q_start, az),
                                 fixed=fixed, iters=150)
    if err > 0.01:
        LOGGER.warn(f'[WARN] 转运点 IK 误差 {err * 1000:.0f} mm')
    LOGGER.info(f'  [TRANSIT] 先到半径 {args.transit_radius:.2f} m、'
                f'高 {args.transit_height:.2f} m 的转运点 ...')
    node.move_to(with_fingers(q_transit, fingers), args.move_sec, args.profile)
    node.wait_until(with_fingers(q_transit, fingers), timeout=args.settle_sec)

    pre_target = [target[0], target[1], target[2] + args.pregrasp_height]
    q_pre, err, _ = solve_ik(joints, chain, dict(node.state), pre_target,
                             limits, q_transit, make_seeds(q_transit, az),
                             fixed=fixed, iters=150)
    if err > 0.005:
        LOGGER.warn(f'[WARN] 预置点 IK 误差 {err * 1000:.0f} mm，仍尝试下降')
    LOGGER.info(f'  [DESCEND] 再移到目标正上方 {args.pregrasp_height:.2f} m ...')
    node.move_to(with_fingers(q_pre, fingers), args.move_sec, args.profile)
    node.wait_until(with_fingers(q_pre, fingers), timeout=args.settle_sec)

    q_cur = q_pre
    last_z = None
    stall = 0
    contact = False
    contact_state = None
    for step in range(1, args.descend_steps + 1):
        z = max(target[2], pre_target[2] - step * args.descend_step)
        q_step, err, _ = solve_ik(joints, chain, dict(node.state),
                                  [target[0], target[1], z], limits,
                                  q_cur, [q_cur], fixed=fixed, iters=80)
        if err > 0.01:
            LOGGER.warn(f'[WARN] 下探第 {step} 步 IK 不可达（{err * 1000:.0f} mm），停止')
            break

        node.move_to(with_fingers(q_step, fingers), args.descend_sec, 'quintic')
        node.spin_once(0.25)   # 给控制器一点时间，等实际位置跟上

        actual = {n: node.state.get(n, 0.0) for n in ALL_JOINTS}
        _, t_act = q2.fk(joints, chain, actual)
        tip_z = lowest_link_z(joints, actual, {})
        eff = max((abs(node.effort.get(n, 0.0)) for n in FINGER_JOINTS), default=0.0)
        dz = None if last_z is None else last_z - t_act[2]
        LOGGER.info(f'  [DESCEND] step {step:02d}: z={t_act[2]:.4f} m, '
                    f'最低点={tip_z:.4f} m, '
                    f'dz={0.0 if dz is None else dz * 1000:.2f} mm, '
                    f'指力矩={eff:.3f} N·m')

        # 只有实际已经跟到指令附近，才算“被顶住”；仍在追赶时 dz 小是正常的
        near_cmd = abs(t_act[2] - z) < 0.01
        if near_cmd and dz is not None and dz < args.contact_z_tol:
            stall += 1
        else:
            stall = 0

        # 到达中心仍没有停滞/力矩：
        # 恐龙是硬玩具，碰到后会滑移/翻倒；软玩具会被压扁。两者的 z 都可能
        # 一直下降，但到中心说明已经接触并把它推走/压到，按接触处理。
        # 刚性魔方如果一路无阻力到中心，更可能是被扫走了，不能算接触。
        if t_act[2] <= target[2] + 0.0005:
            contact_state = actual
            if movable_toy:
                contact = True
                LOGGER.info('[CONTACT] 已到玩具中心（玩具被推动/压缩，'
                            '按接触处理），停止下探')
            else:
                contact = False
                LOGGER.warn('[WARN] 已下探到玩具中心仍未检测到接触，'
                            '可能玩具已被扫走或目标位姿不对')
            break

        # 接触判据：连续两步几乎不下沉 / 指力矩超阈值
        if stall >= 2 or eff > args.contact_effort:
            contact = True
            contact_state = actual
            reason = '下沉停滞' if stall >= 2 else '指力矩'
            LOGGER.info(f'  [CONTACT] 第 {step} 步判定接触（{reason}），停止下探')
            break

        last_z = t_act[2]
        q_cur = q_step

    if contact_state is None:
        contact_state = {n: node.state.get(n, 0.0) for n in ALL_JOINTS}

    # 接触后回退，避免一直压着玩具；答案仍用接触瞬间的状态
    if contact and args.retract_height > 0.0:
        _, t_now = q2.fk(joints, chain, contact_state)
        back_z = max(target[2], t_now[2]) + args.retract_height
        q_back, err, _ = solve_ik(joints, chain, dict(node.state),
                                  [target[0], target[1], back_z], limits,
                                  q_cur, [q_cur], fixed=fixed, iters=80)
        if err < 0.02:
            LOGGER.info(f'  [RETRACT] 回退 {args.retract_height:.2f} m ...')
            node.move_to(with_fingers(q_back, fingers), 2.0, 'quintic')
            node.wait_until(with_fingers(q_back, fingers), timeout=args.settle_sec)

    return contact, contact_state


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

    # 3) 目标点 = 输入给的玩具中心，不加任何抬高量
    override = case_override(case, args.case_params)
    lift = override.get('lift', args.lift)

    _, toy_base = toy_in_base(case)
    target = [toy_base[0], toy_base[1], toy_base[2]]
    LOGGER.info(f'  target(base) = [{target[0]:.4f}, {target[1]:.4f}, '
                f'{target[2]:.4f}]（玩具中心）')

    # 4) 7 维 IK（升降 + 6 臂，位置 + 姿态）
    fixed = {n: init_state[n] for n in args.fixed_joints if n in IK_JOINTS}
    if lift is not None:
        fixed[LIFT_JOINT] = lift
    init_q = {n: init_state[n] for n in IK_JOINTS}
    az = math.atan2(target[1], target[0])
    q_goal, err, tilt = solve_ik(joints, chain, init_state, target, limits,
                                 init_q, make_seeds(init_q, az), fixed=fixed)
    LOGGER.info(f'  IK err = {err * 1000:.2f} mm, tilt = {tilt:.2f}°, q = ' +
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

    # 6) 从上方慢慢下探，接触即停（不再直接走到中心硬压）
    movable_toy = case.get('name') in ('dinosaur', 'soft_toy')
    contact, contact_state = descend_to_contact(
        node, target, joints, chain, limits, fingers, q_goal, args, fixed,
        movable_toy=movable_toy)
    LOGGER.info(f'  [TOUCH] 接触判定：{"是" if contact else "否（已到预设下探上限）"}')

    # 7) 保持 1.5 秒，让机械臂稳定
    hold_until = time.time() + args.hold_sec
    while time.time() < hold_until:
        node.spin_once(0.05)

    # 8) 答案必须用“实际”关节角；用接触瞬间的快照，回退不影响答案
    actual = contact_state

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
    if not contact and dist_target > 2.0 * args.tol:
        LOGGER.warn(f'[WARN] 未检测到接触，且离玩具中心 {dist_target * 1000:.1f} mm')
    return answer


def main():
    parser = argparse.ArgumentParser(description='八界杯初赛 题目三：Isaac Sim 触碰玩具')
    parser.add_argument('--input-dir', default=DEFAULT_INPUT_DIR)
    parser.add_argument('--output-dir', default=DEFAULT_OUTPUT_DIR)
    parser.add_argument('--only', default=None)
    parser.add_argument('--lift', type=float, default=None,
                        help='固定升降高度（米）；默认 None，升降参与 IK 自行求解')
    parser.add_argument('--fixed-joints', default='',
                        help='固定不参与 IK 的关节，逗号分隔；默认空，全部参与')
    parser.add_argument('--lift-first', dest='lift_first', action='store_true',
                        default=True, help='先抬升降，再动机械臂（默认开）')
    parser.add_argument('--no-lift-first', dest='lift_first', action='store_false')
    parser.add_argument('--lift-sec', type=float, default=3.0,
                        help='单独抬升降的时长（秒）')
    parser.add_argument('--case-params', default=None,
                        help='按测例覆盖参数（JSON 字符串或文件），'
                             '如 {"touch_toy_1": {"lift": 0.1}}')
    parser.add_argument('--dry-run', action='store_true')
    parser.add_argument('--reset-sec', type=float, default=4.0)
    parser.add_argument('--move-sec', type=float, default=6.0)
    parser.add_argument('--hold-sec', type=float, default=1.5)
    parser.add_argument('--settle-sec', type=float, default=4.0)
    parser.add_argument('--profile', default='trapezoid',
                        choices=['linear', 'quintic', 'trapezoid'])
    parser.add_argument('--transit-radius', type=float, default=0.40,
                        help='高空转运点的水平半径（米）')
    parser.add_argument('--transit-height', type=float, default=0.30,
                        help='高空转运点的高度（米）')
    parser.add_argument('--pregrasp-height', type=float, default=0.10,
                        help='下探起点在玩具中心上方的距离（米）')
    parser.add_argument('--descend-step', type=float, default=0.004,
                        help='每次下探步长（米）')
    parser.add_argument('--descend-steps', type=int, default=40,
                        help='最多下探步数')
    parser.add_argument('--descend-sec', type=float, default=0.35,
                        help='每步下探时长（秒）')
    parser.add_argument('--contact-z-tol', type=float, default=0.0008,
                        help='连续两步实际 z 下降小于此值即判接触（米）')
    parser.add_argument('--contact-effort', type=float, default=0.15,
                        help='指关节力矩接触阈值（N·m）')
    parser.add_argument('--retract-height', type=float, default=0.03,
                        help='接触后回退高度（米）')
    parser.add_argument('--tol', type=float, default=0.005)

    parser.add_argument('--log-file', default=os.path.join(BASE_DIR, 'assets', 'q3_run.log'),
                        help='运行日志路径；传空字符串则不写文件')
    parser.add_argument('--state-timeout', type=float, default=STATE_TIMEOUT,
                        help='等 /joint_states 的超时（秒）')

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
            lift = override.get('lift', args.lift)

            _, t_toy_base = toy_in_base(case)
            target = [t_toy_base[0], t_toy_base[1], t_toy_base[2]]
            LOGGER.info(f'[CASE] {case["id"]} ({case.get("name", "")})')
            LOGGER.info(f'  toy(base)    = [{t_toy_base[0]:.4f}, {t_toy_base[1]:.4f}, '
                  f'{t_toy_base[2]:.4f}]')
            LOGGER.info(f'  target(base) = [{target[0]:.4f}, {target[1]:.4f}, '
                  f'{target[2]:.4f}]  (玩具中心, '
                  f'lift={"free" if lift is None else f"{lift:.2f}"})')

            init_state = {n: float(case['joint_state'].get(n, 0.0))
                          for n in ALL_JOINTS}
            fixed = {n: init_state[n] for n in args.fixed_joints if n in IK_JOINTS}
            if lift is not None:
                fixed[LIFT_JOINT] = lift
            init_q = {n: init_state[n] for n in IK_JOINTS}
            az = math.atan2(target[1], target[0])
            q_goal, err, tilt = solve_ik(joints, chain, init_state, target, limits,
                                         init_q, make_seeds(init_q, az), fixed=fixed)
            LOGGER.info(f'  IK err = {err * 1000:.2f} mm, tilt = {tilt:.2f}°, q = ' +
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