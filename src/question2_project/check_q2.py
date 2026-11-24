"""题目二自检：验证官方示例、关节不变性、往返变换和输出结构。

用法（在作品仓库根目录）：
    python3 src/question2_project/check_q2.py

依赖 q2.py，不修改它。
"""

import importlib.util
import json
import math
import os

HERE = os.path.dirname(os.path.abspath(__file__))
BASE = os.path.abspath(os.path.join(HERE, '..', '..'))
IMPL = os.path.join(HERE, 'q2.py')

spec = importlib.util.spec_from_file_location('q2_impl', IMPL)
q2 = importlib.util.module_from_spec(spec)
spec.loader.exec_module(q2)

JOINTS = q2.load_joints(q2.DEFAULT_URDF)
CHAIN = q2.build_chain(JOINTS)

FAILS = []


def check(name, cond, detail=''):
    if cond:
        print(f'  [OK]   {name}')
    else:
        FAILS.append(name)
        print(f'  [FAIL] {name} {detail}')


def close(a, b, tol=1e-6):
    return abs(a - b) <= tol


def pose_equal(a, b, tol=1e-6):
    return (all(close(x, y, tol) for x, y in zip(a['xyz'], b['xyz']))
            and all(close(x, y, tol) for x, y in zip(a['rpy'], b['rpy']))
            and all(close(x, y, tol) for x, y in zip(a['quat_xyzw'], b['quat_xyzw'])))


DEMO = {
    'id': 'demo_zero',
    'joint_state': {},
    'scene_object_in_base_footprint': {'xyz': [0.5, -0.5, 0.3], 'rpy': [0.0, 0.0, 0.0]},
}

EXPECT_LINK = {
    'xyz': [1.103715, -0.062685, 0.629136],
    'rpy': [0.0, 0.000832, 0.0],
    'quat_xyzw': [0.0, 0.000416, 0.0, 1.0],
}

EXPECT_OBJ = {
    'xyz': [-0.603441, -0.437315, -0.329638],
    'rpy': [0.0, -0.000832, 0.0],
    'quat_xyzw': [0.0, -0.000416, 0.0, 1.0],
}


def main():
    print('1) 官方 demo_zero 示例')
    out = q2.solve_case(DEMO, JOINTS, CHAIN)
    check('id 沿用', out['id'] == 'demo_zero')
    check('objects_link 位姿', pose_equal(out['objects_link_in_base_footprint'], EXPECT_LINK),
          out['objects_link_in_base_footprint'])
    check('scene_object 位姿', pose_equal(out['scene_object_in_objects_link'], EXPECT_OBJ),
          out['scene_object_in_objects_link'])

    ref = out['objects_link_in_base_footprint']

    print('2) 无关关节不应影响结果')
    for patch in ({'pitch_joint': 1.0},
                  {'arm_finger_joint1': 0.5, 'arm_finger_joint2': 0.5}):
        case = json.loads(json.dumps(DEMO))
        case['joint_state'].update(patch)
        got = q2.solve_case(case, JOINTS, CHAIN)['objects_link_in_base_footprint']
        check(f'{patch} 不改变输出', pose_equal(got, ref), got['xyz'])

    print('3) lift_joint 是纯 z 平移')
    case = json.loads(json.dumps(DEMO))
    case['joint_state']['lift_joint'] = 0.2
    got = q2.solve_case(case, JOINTS, CHAIN)['objects_link_in_base_footprint']
    check('lift +0.2 -> z +0.2',
          close(got['xyz'][2] - ref['xyz'][2], 0.2)
          and close(got['xyz'][0], ref['xyz'][0])
          and close(got['xyz'][1], ref['xyz'][1]),
          str(got['xyz']))

    print('4) joint6 只改姿态')
    case = json.loads(json.dumps(DEMO))
    case['joint_state']['joint6'] = 1.0
    got = q2.solve_case(case, JOINTS, CHAIN)['objects_link_in_base_footprint']
    check('位置不变', all(close(a, b) for a, b in zip(got['xyz'], ref['xyz'])))
    check('姿态改变', not all(close(a, b) for a, b in zip(got['quat_xyzw'], ref['quat_xyzw'])))

    print('5) 往返变换')
    R, t = q2.fk(JOINTS, CHAIN, {})
    R_inv, t_inv = q2.invert(R, t)
    R_obj = q2.rpy_to_R(0.0, 0.0, 0.0)
    t_obj = [0.5, -0.5, 0.3]
    R_lo = q2.mat_mul(R_inv, R_obj)
    t_lo = [t_inv[i] + q2.mat_vec(R_inv, t_obj)[i] for i in range(3)]
    R_back = q2.mat_mul(R, R_lo)
    t_back = [t[i] + q2.mat_vec(R, t_lo)[i] for i in range(3)]
    check('旋转可还原', max(abs(R_back[i][j] - R_obj[i][j])
                            for i in range(3) for j in range(3)) < 1e-9)
    check('平移可还原', max(abs(t_back[i] - t_obj[i]) for i in range(3)) < 1e-9)

    print('6) 姿态表示自洽')
    R_nonzero, _ = q2.fk(JOINTS, CHAIN, {'joint2': 2.7925, 'joint3': 1.7454, 'joint5': -2.2689})
    R_rpy = q2.rpy_to_R(*q2.R_to_rpy(R_nonzero))
    check('rpy 可还原矩阵',
          max(abs(R_rpy[i][j] - R_nonzero[i][j]) for i in range(3) for j in range(3)) < 1e-12)
    quat = q2.R_to_quat(R_nonzero)
    check('四元数模长 1', close(math.sqrt(sum(v * v for v in quat)), 1.0, 1e-12))

    print('7) answers 输出结构')
    ans_file = os.path.join(BASE, 'answers', 'q2_demo_output.jsonl')
    if not os.path.isfile(ans_file):
        check('answers/q2_demo_output.jsonl 存在', False, ans_file)
    else:
        lines = [x for x in open(ans_file) if x.strip()]
        check('只有 1 行', len(lines) == 1, str(len(lines)))
        row = json.loads(lines[0])
        check('顶层字段齐全',
              set(row) == {'id', 'objects_link_in_base_footprint', 'scene_object_in_objects_link'},
              str(set(row)))
        check('位姿字段齐全',
              all(set(row[k]) == {'xyz', 'rpy', 'quat_xyzw'}
                  for k in ('objects_link_in_base_footprint', 'scene_object_in_objects_link')))
        check('姿态与官方一致',
              pose_equal(row['objects_link_in_base_footprint'], EXPECT_LINK)
              and pose_equal(row['scene_object_in_objects_link'], EXPECT_OBJ))

    print()
    if FAILS:
        print(f'[FAILED] {len(FAILS)} 项: {FAILS}')
        return 1
    print('[PASS] 题二自检全部通过')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())