"""题目二：正向运动学与坐标变换。

流程：
    1. 解析官方 URDF，取全部关节的 type / parent / child / xyz / rpy / axis；
    2. 从 objects_link 沿 parent 回溯到 base_footprint，得到 12 关节运动链；
    3. 沿链累积位姿 (R, t)：平移 origin.xyz -> 旋转 origin.rpy -> 关节运动；
    4. 输出 objects_link 在底盘系的位姿，以及物体在 objects_link 系的位姿。

用法（在作品仓库根目录执行）：
    python3 src/question2_project/q2.py
    python3 src/question2_project/q2.py --input-dir inputs --output-dir answers

输出：
    answers/q2_demo_output.jsonl，一行一个测例（id + 两个位姿）。
"""

import argparse
import glob
import json
import math
import os
import sys
import threading
import time
import xml.etree.ElementTree as ET

# 默认路径都相对于仓库根目录，评审把仓库放到任何位置都能跑
BASE_DIR = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..'))
DEFAULT_INPUT_DIR = os.path.join(BASE_DIR, 'inputs')
DEFAULT_OUTPUT_DIR = os.path.join(BASE_DIR, 'answers')
DEFAULT_URDF = os.path.join(BASE_DIR, 'src/question2_project/model/bajie_robot.urdf')


def _tee_output(path):
    """把 stdout/stderr 同时写到终端和日志文件。"""
    os.makedirs(os.path.dirname(path), exist_ok=True)
    log_file = open(path, 'w', encoding='utf-8', buffering=1)
    lock = threading.Lock()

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

    sys.stdout.flush()
    sys.stderr.flush()
    hook(1)
    hook(2)
    return log_file


def _vec(element, attr, default=(0.0, 0.0, 0.0)):
    """读取 element 的 attr 属性并拆成 float 列表；缺失时返回 default。

    xyz/rpy 是标签属性（attribute），必须用 .get()，不能用 .text。
    """
    # 有的关节不写 <origin> 或 <axis>，按单位值兜底
    if element is None or element.get(attr) is None:
        return list(default)
    return [float(v) for v in element.get(attr).split()]


def load_joints(path):
    """解析 URDF，返回 {关节名: {type, parent, child, xyz, rpy, axis}}。"""
    joints = {}
    root = ET.parse(path).getroot()

    for joint in root.findall('joint'):
        # 只读 <joint>；<link> 里的 visual/collision/inertial 题二用不到
        # <joint> 自己的属性只有 name/type，其余都是子元素
        origin = joint.find('origin')
        axis = joint.find('axis')
        parent = joint.find('parent')
        child = joint.find('child')

        name = joint.get('name')
        if parent is None or child is None:
            raise ValueError(f'关节 {name} 缺少 <parent> 或 <child>')

        joints[name] = {
            'type': joint.get('type'),
            'parent': parent.get('link'),
            'child': child.get('link'),
            'rpy': _vec(origin, 'rpy'),
            'xyz': _vec(origin, 'xyz'),
            'axis': _vec(axis, 'xyz', (1.0, 0.0, 0.0)),
        }

    return joints


def build_chain(joints, leaf='objects_link', root='base_footprint'):
    """从 leaf 沿 parent 回溯到 root，返回 root -> leaf 的关节名列表。"""
    # 反查表：child 连杆名 -> 关节名。
    # URDF 是树，从叶子往上走是唯一路径，不会误入头部/轮子分支。
    joint_of_child = {joint['child']: name for name, joint in joints.items()}

    chain = []
    link = leaf
    while link != root:
        if link not in joint_of_child:
            raise ValueError(
                f'从 {leaf} 回溯到 {root} 时在 {link} 断链，找不到连到它的关节')
        name = joint_of_child[link]       # 这个 link 是由哪个关节连上来的
        chain.append(name)
        link = joints[name]['parent']     # 继续往上一级
    return chain[::-1]                    # 回溯得到的是 leaf->root，反转成 root->leaf


def mat_mul(A, B):
    """3x3 矩阵相乘：C[i][j] = sum_k A[i][k] * B[k][j]。"""
    result = [[0.0] * 3 for _ in range(3)]
    for i in range(3):                    # 结果的行
        for j in range(3):                # 结果的列
            for k in range(3):            # 公共维度：A 的列 / B 的行
                result[i][j] += A[i][k] * B[k][j]
    return result


def mat_vec(A, v):
    """3x3 矩阵乘列向量：result[i] = A 第 i 行 与 v 的点积。"""
    result = [0.0] * 3
    for i in range(3):
        for j in range(3):
            result[i] += A[i][j] * v[j]
    return result


def axis_angle_R(axis, angle):
    """罗德里格斯公式：绕 axis 转 angle 弧度的旋转矩阵。"""
    kx, ky, kz = axis
    cos_a = math.cos(angle)
    sin_a = math.sin(angle)
    one_minus_cos = 1.0 - cos_a

    # 轴必须先归一化，否则同样的角度会因为轴长不同而转得更多
    norm = math.sqrt(kx * kx + ky * ky + kz * kz)
    if norm == 0:                         # fixed 关节的 axis 是 [0,0,0]
        return [[1.0, 0.0, 0.0],
                [0.0, 1.0, 0.0],
                [0.0, 0.0, 1.0]]
    kx, ky, kz = kx / norm, ky / norm, kz / norm

    # R = I + sinθ·K + (1-cosθ)·K²，这里直接展开成 3x3 的 9 个元素
    return [[cos_a + kx * kx * one_minus_cos,
             kx * ky * one_minus_cos - kz * sin_a,
             kx * kz * one_minus_cos + ky * sin_a],
            [ky * kx * one_minus_cos + kz * sin_a,
             cos_a + ky * ky * one_minus_cos,
             ky * kz * one_minus_cos - kx * sin_a],
            [kz * kx * one_minus_cos - ky * sin_a,
             kz * ky * one_minus_cos + kx * sin_a,
             cos_a + kz * kz * one_minus_cos]]


def rpy_to_R(roll, pitch, yaw):
    """URDF 固定轴 RPY -> 旋转矩阵：R = Rz(yaw) * Ry(pitch) * Rx(roll)。"""
    # 顺序不能反：URDF 的 rpy 等价于“先 roll、再 pitch、最后 yaw”，矩阵写在左边
    Rz = axis_angle_R([0.0, 0.0, 1.0], yaw)
    Ry = axis_angle_R([0.0, 1.0, 0.0], pitch)
    Rx = axis_angle_R([1.0, 0.0, 0.0], roll)
    return mat_mul(mat_mul(Rz, Ry), Rx)


def fk(joints, chain, joint_state):
    """正运动学：返回 (R, t)，即 objects_link 相对 base_footprint 的位姿。

    joint_state 为 {关节名: 弧度/米}，缺失的关节按 0 处理。
    """
    # 初始位姿 = base_footprint 自身：位置在原点、朝向为单位阵
    R = [[1.0, 0.0, 0.0],
         [0.0, 1.0, 0.0],
         [0.0, 0.0, 1.0]]
    t = [0.0, 0.0, 0.0]

    for name in chain:
        joint = joints[name]

        # 1) 平移：origin.xyz 是在父坐标系里量的，
        #    所以用“更新 origin 旋转之前”的 R 把它转到 base
        delta = mat_vec(R, joint['xyz'])
        t = [t[i] + delta[i] for i in range(3)]

        # 2) 安装旋转：叠加 origin.rpy 后，子坐标系才就位
        R = mat_mul(R, rpy_to_R(*joint['rpy']))

        # 3) 关节运动
        value = joint_state.get(name, 0.0)
        if joint['type'] == 'prismatic':
            # 沿轴平移 value 米；轴方向要先转到 base
            delta = mat_vec(R, [a * value for a in joint['axis']])
            t = [t[i] + delta[i] for i in range(3)]
        elif joint['type'] in ('revolute', 'continuous'):
            # 绕轴转 value 弧度；右乘 = 在当前子坐标系里转
            R = mat_mul(R, axis_angle_R(joint['axis'], value))
        # fixed：没有运动项，跳过

    return R, t


def R_to_rpy(R):
    """旋转矩阵 -> [roll, pitch, yaw]（URDF 固定轴约定）。"""
    # |cos(pitch)| = sqrt(R00² + R10²)，同时用来判断万向锁
    cos_pitch = math.hypot(R[0][0], R[1][0])

    if cos_pitch > 1e-9:
        # 由 R = Rz·Ry·Rx 展开：
        #   R20 = -sin(p)
        #   R21 = cos(p)sin(r),  R22 = cos(p)cos(r)
        #   R10 = cos(p)sin(y),  R00 = cos(p)cos(y)
        roll = math.atan2(R[2][1], R[2][2])
        pitch = math.atan2(-R[2][0], cos_pitch)
        yaw = math.atan2(R[1][0], R[0][0])
    else:
        # 万向锁：pitch = ±90°，roll 和 yaw 不再独立，只能约定 yaw = 0
        roll = math.atan2(-R[1][2], R[1][1])
        pitch = math.atan2(-R[2][0], cos_pitch)
        yaw = 0.0

    return [roll, pitch, yaw]


def R_to_quat(R):
    """旋转矩阵 -> 四元数 [x, y, z, w]，归一化且 w >= 0。

    四种分支按迹/对角元挑最大分量做分母，避免除以接近 0 的数。
    """
    trace = R[0][0] + R[1][1] + R[2][2]
    max_diag = max(R[0][0], R[1][1], R[2][2])

    if trace > 0:
        # trace = 4w² - 1，此时 w 分量最大，先算 w 最稳
        scale = math.sqrt(trace + 1.0) * 2
        x = (R[2][1] - R[1][2]) / scale
        y = (R[0][2] - R[2][0]) / scale
        z = (R[1][0] - R[0][1]) / scale
        w = 0.25 * scale
    elif R[0][0] >= R[1][1] and R[0][0] >= R[2][2]:
        # x 分量最大：x 用 0.25*scale 直接算，其余用对称/反对称组合
        scale = math.sqrt(1.0 + R[0][0] - R[1][1] - R[2][2]) * 2
        x = 0.25 * scale
        y = (R[0][1] + R[1][0]) / scale
        z = (R[0][2] + R[2][0]) / scale
        w = (R[2][1] - R[1][2]) / scale
    elif R[1][1] >= R[2][2]:
        # y 分量最大
        scale = math.sqrt(1.0 + R[1][1] - R[0][0] - R[2][2]) * 2
        x = (R[0][1] + R[1][0]) / scale
        y = 0.25 * scale
        z = (R[1][2] + R[2][1]) / scale
        w = (R[0][2] - R[2][0]) / scale
    else:
        # z 分量最大
        scale = math.sqrt(1.0 + R[2][2] - R[0][0] - R[1][1]) * 2
        x = (R[0][2] + R[2][0]) / scale
        y = (R[1][2] + R[2][1]) / scale
        z = 0.25 * scale
        w = (R[1][0] - R[0][1]) / scale

    # 归一化（矩阵有浮点误差，算出来的四元数模长不一定精确为 1）
    norm = math.sqrt(x * x + y * y + z * z + w * w)
    x, y, z, w = x / norm, y / norm, z / norm, w / norm

    # q 与 -q 表示同一个旋转，统一取 w >= 0，和官方示例符号一致
    if w < 0:
        x, y, z, w = -x, -y, -z, -w

    return [x, y, z, w]


def invert(R, t):
    """刚体变换求逆：返回 (R^T, -R^T * t)。"""
    # 旋转矩阵正交，逆就是转置；不需要真的求 3x3 逆矩阵
    R_T = [[R[j][i] for j in range(3)] for i in range(3)]

    # p_base = R·p_link + t  =>  p_link = Rᵀ·p_base - Rᵀ·t
    t_inv = [-v for v in mat_vec(R_T, t)]
    return R_T, t_inv


def pose_dict(R, t):
    """(R, t) -> 题目要求的位姿字典，数值保留 6 位小数。"""
    # round(v, 6) 保留 6 位；+0.0 把 -0.0 归一成 0.0
    return {
        'xyz': [round(v, 6) + 0.0 for v in t],
        'rpy': [round(v, 6) + 0.0 for v in R_to_rpy(R)],
        'quat_xyzw': [round(v, 6) + 0.0 for v in R_to_quat(R)],
    }


def solve_case(case, joints, chain):
    """单个测例：输入 dict -> 输出 dict（id + 两个位姿）。"""
    for key in ('joint_state', 'scene_object_in_base_footprint'):
        if key not in case:
            raise ValueError(f'{case.get("id")} 缺少字段 {key}')

    # 1) 关节状态 -> 夹爪在底盘系下的位姿
    joint_state = case.get('joint_state') or {}
    R_link, t_link = fk(joints, chain, joint_state)

    # 2) 物体在底盘系下的位姿（题目输入直接给出）
    object_pose = case.get('scene_object_in_base_footprint') or {}
    R_obj = rpy_to_R(*(object_pose.get('rpy') or [0.0, 0.0, 0.0]))
    t_obj = list(object_pose.get('xyz') or [0.0, 0.0, 0.0])

    # 3) 换观察者：T_obj_in_link = (T_link)^-1 * T_obj
    #    先对物体做 T_obj（物体->base），再做 T_link⁻¹（base->link）
    R_inv, t_inv = invert(R_link, t_link)
    R_obj_in_link = mat_mul(R_inv, R_obj)
    t_obj_in_link = [t_inv[i] + mat_vec(R_inv, t_obj)[i] for i in range(3)]

    return {
        'id': case.get('id'),
        'objects_link_in_base_footprint': pose_dict(R_link, t_link),
        'scene_object_in_objects_link': pose_dict(R_obj_in_link, t_obj_in_link),
    }


def output_filename(input_name):
    """q2_demo_input.jsonl -> q2_demo_output.jsonl；其它名字追加 _output。"""
    if 'input' in input_name:
        return input_name.replace('input', 'output')
    stem, ext = os.path.splitext(input_name)
    return f'{stem}_output{ext or ".jsonl"}'


def main():
    # 参数默认值已经指向仓库内的 inputs/ 和 answers/，不传也能跑
    parser = argparse.ArgumentParser(description='八界杯初赛 题目二：正向运动学与坐标变换')
    parser.add_argument('--input-dir', default=DEFAULT_INPUT_DIR)
    parser.add_argument('--output-dir', default=DEFAULT_OUTPUT_DIR)
    parser.add_argument('--urdf', default=DEFAULT_URDF)
    parser.add_argument('--log-file', default=os.path.join(BASE_DIR, 'assets', 'q2_run.log'),
                        help='运行日志路径；传空字符串则不写文件')
    args = parser.parse_args()

    log_handle = None
    if args.log_file:
        log_handle = _tee_output(args.log_file)

    joints = load_joints(args.urdf)
    chain = build_chain(joints)
    print(f'[INFO] 运动链: {" -> ".join(chain)}')

    # 只匹配 q2*.jsonl，避免误读 q1/q3 的输入、覆盖它们的答案
    input_files = sorted(glob.glob(os.path.join(args.input_dir, 'q2*.jsonl')))
    if not input_files:
        print(f'[ERROR] {args.input_dir} 下没有 q2*.jsonl 输入', file=sys.stderr)
        if log_handle is not None:
            log_handle.flush()
            time.sleep(0.1)
        return 1
    os.makedirs(args.output_dir, exist_ok=True)

    total = 0
    failed = 0
    for path in input_files:
        input_name = os.path.basename(path)
        with open(path) as fin:
            # JSONL：一行一个完整 JSON；空行跳过
            cases = [json.loads(line) for line in fin if line.strip()]

        output_path = os.path.join(args.output_dir, output_filename(input_name))
        print(f'[INFO] {input_name}: {len(cases)} 个测例 -> {output_path}')

        with open(output_path, 'w') as fout:
            for case in cases:
                try:
                    answer = solve_case(case, joints, chain)
                except Exception as exc:      # 单个测例失败不中断整个文件
                    failed += 1
                    print(f'[ERROR] {case.get("id")}: {exc!r}', file=sys.stderr)
                    continue
                fout.write(json.dumps(answer) + '\n')
                fout.flush()                  # 每行落盘，中途崩溃不丢已算结果
                total += 1
                print(f'  - {answer["id"]}')

    print(f'[DONE] 完成 {total} 个测例，失败 {failed} 个')
    if log_handle is not None:
        sys.stdout.flush()
        sys.stderr.flush()
        log_handle.flush()
        time.sleep(0.1)
    return 0 if failed == 0 else 1


if __name__ == '__main__':
    sys.exit(main())