"""Q2 纯运动学核心（去掉输入/输出部分）。

保留：
    - URDF 解析（load_joints / build_chain）
    - 矩阵与旋转（mat_mul / mat_vec / axis_angle_R / rpy_to_R）
    - 正运动学（fk）
    - 姿态表示与换系（R_to_rpy / R_to_quat / invert / pose_dict）

不包含：
    - argparse、JSONL 读写、文件路径、批量入口

原始完整版仍在 q2.py，未改动。
"""

import math
import os
import xml.etree.ElementTree as ET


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

def main():
    """逐个演示 q2_core 里每个函数的作用，每个函数至少打印一次。"""
    here = os.path.dirname(os.path.abspath(__file__))
    urdf_path = os.path.join(here, 'model', 'bajie_robot.urdf')
    if not os.path.exists(urdf_path):
        print(f'[ERROR] 找不到 URDF：{urdf_path}')
        return 1

    # 1) _vec：从 XML 元素里读 xyz / rpy 这类属性
    element = ET.fromstring('<origin xyz="1 2 3" rpy="0 0 0"/>')
    print('[1] _vec：把 XML 属性拆成浮点列表 ->', _vec(element, 'xyz'))

    # 2) load_joints：解析 URDF，返回 {关节名: 参数}
    joints = load_joints(urdf_path)
    sample = joints['joint1']
    print(f'[2] load_joints：共 {len(joints)} 个关节；'
          f'joint1 的 type={sample["type"]}, axis={sample["axis"]}')

    # 3) build_chain：从对象链回溯，得到 base_footprint -> objects_link
    chain = build_chain(joints)
    print(f'[3] build_chain：链路长度 {len(chain)}')
    print('    链路：', ' -> '.join(chain))

    # 4) mat_mul：3x3 矩阵相乘
    A = [[1.0, 2.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]
    B = [[0.0, -1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0]]
    print('[4] mat_mul：A·B 第 0 行 =', [round(v, 3) for v in mat_mul(A, B)[0]])

    # 5) mat_vec：矩阵乘向量
    v = [1.0, 2.0, 3.0]
    print('[5] mat_vec：A·v =', [round(x, 3) for x in mat_vec(A, v)])

    # 6) axis_angle_R：绕 z 轴转 90°
    Rz90 = axis_angle_R([0.0, 0.0, 1.0], math.pi / 2.0)
    print('[6] axis_angle_R：绕 z 轴 90° 后 x 轴 ->',
          [round(Rz90[i][0], 3) for i in range(3)])

    # 7) rpy_to_R：URDF 的 rpy 转旋转矩阵
    R_rpy = rpy_to_R(0.0, 0.0, math.pi / 2.0)
    print('[7] rpy_to_R：(0, 0, 90°) 的 R 第 0 行 =',
          [round(v, 3) for v in R_rpy[0]])

    # 8) fk：零位正运动学，得到夹爪相对底盘的位姿
    zero_state = {name: 0.0 for name in [
        'lift_joint', 'pitch_joint', 'joint1', 'joint2', 'joint3',
        'joint4', 'joint5', 'joint6',
        'arm_finger_joint1', 'arm_finger_joint2']}
    R_fk, t_fk = fk(joints, chain, zero_state)
    print('[8] fk：零位 TCP 位置 =', [round(v, 4) for v in t_fk])

    # 9) R_to_rpy：把旋转矩阵转回 rpy
    print('[9] R_to_rpy：零位 rpy =',
          [round(v, 6) + 0.0 for v in R_to_rpy(R_fk)])

    # 10) R_to_quat：把旋转矩阵转成四元数
    print('[10] R_to_quat：零位 quat_xyzw =',
          [round(v, 6) + 0.0 for v in R_to_quat(R_fk)])

    # 11) invert：求逆变换；用逆变换把 TCP 拉回原点
    R_inv, t_inv = invert(R_fk, t_fk)
    back = [t_inv[i] + mat_vec(R_inv, t_fk)[i] for i in range(3)]
    print('[11] invert：逆变换的 t =', [round(v, 4) for v in t_inv],
          '；用它变换回原点 =', [round(v, 6) for v in back])

    # 12) pose_dict：统一成题目要求的位姿字典
    print('[12] pose_dict：', pose_dict(R_fk, t_fk))

    print('\n[OK] q2_core 的 12 个函数都已演示。')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
