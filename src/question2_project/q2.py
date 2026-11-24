import json
import os
import pathlib
import math
import xml.etree.ElementTree as ET
def load_joint(path):
    joints = {}
    root = ET.parse(path).getroot()
    for j in root.findall('joint'):
        joints[j.get('name')] = {
            'type': j.get('type'),
            'parent': j.find('parent').get('link'),
            'child': j.find('child').get('link'),
            'rpy':  [float(v) for v in j.find('origin').get('rpy').split()],
            'xyz':  [float(v) for v in j.find('origin').get('xyz').split()],
            'axis': [float(v) for v in j.find('axis').get('xyz').split()],

        }
    return joints
def build_chain(joints, leaf='objects_link', root='base_footprint'):
    parent_of = {j['child']:name for name,j in joints.items()}
    chain = []
    while leaf != root:
        joint = parent_of[leaf]
        chain.append(joint)
        leaf = joints[joint]['parent']
    return chain[::-1]

def mat_mul(A,B):
    ans = [[0.0] * 3 for _ in range(3)]
    for i in range(3):
        for j in range(3):
            for k in range(3):
                ans[i][j] += A[i][k] * B[k][j]
    return ans

def mat_vec(A, v):
    ans = [0.0]*3
    for i in range(3):
        for j in range(3):
            ans[i] += A[i][j] * v[j]  
    return ans

def axis_angle_R(axis, q): 
    kx = axis[0];ky = axis[1];kz = axis[2]
    c = math.cos(q)
    s = math.sin(q)
    C = 1-c
    n = math.sqrt(kx*kx + ky*ky + kz*kz)
    if n == 0:
        return [[1,0,0],
                [0,1,0],
                [0,0,1]]
    kx, ky, kz = kx/n, ky/n, kz/n
    return [[c + kx*kx*C,        kx*ky*C - kz*s,   kx*kz*C + ky*s],
            [ky*kx*C + kz*s,     c + ky*ky*C,      ky*kz*C - kx*s],
            [kz*kx*C - ky*s,     kz*ky*C + kx*s,   c + kz*kz*C]]

def rpy_to_R(r, p, y):
    Rz = axis_angle_R([0,0,1],y)
    Ry = axis_angle_R([0,1,0],p)
    Rx = axis_angle_R([1,0,0],r)
    return mat_mul(mat_mul(Rz,Ry),Rx)

def fk(joints,chain,q):
    t=[0,0,0]
    R = [[1,0,0],
         [0,1,0],
         [0,0,1]]
    for name in chain:
        j = joints[name]
     # 1) 平移：origin.xyz 在父坐标系里，用旧的 R 转到 base
        d = mat_vec(R,j['xyz'])
        t = [(t[i] + d[i]) for i in range(3)]
      # 2) 累积安装旋转
        R = mat_mul(R,rpy_to_R(*j['rpy'])) 
       # 3) 关节运动
        qv = q.get(name,0.0)
        if j['type'] == 'prismatic':
            d = mat_vec(R,[(a * qv)for a in j['axis']])
            t = [(t[i] + d[i]) for i in range(3)]
        elif j['type'] == 'revolute' :
            R = mat_mul(R,axis_angle_R(j['axis'],qv)) 
    return R,t

def R_to_rpy(R):
    cp = math.hypot(R[0][0], R[1][0])

    if cp > 1e-9:
        r = math.atan2(R[2][1], R[2][2])   # R21 = cp·sr, R22 = cp·cr
        p = math.atan2(-R[2][0], cp)      # R20 = -sp
        y = math.atan2(R[1][0], R[0][0])  # R10 = cp·sy, R00 = cp·cy
    else:
        # 万向锁：pitch = ±90°，r 和 y 不唯一，约定 y=0
        r = math.atan2(-R[1][2], R[1][1])
        p = math.atan2(-R[2][0], cp)
        y = 0.0

    return [r, p, y]

def R_to_quat(R):
    tr = R[0][0] + R[1][1] + R[2][2]

    if tr > 0:
        S = math.sqrt(tr + 1.0) * 2
        x = (R[2][1] - R[1][2]) / S
        y = (R[0][2] - R[2][0]) / S
        z = (R[1][0] - R[0][1]) / S
        w = 0.25 * S
    elif max(R[0][0],R[1][1],R[2][2]) == R[0][0]:
        S = math.sqrt(1.0 + R[0][0] - R[1][1] - R[2][2]) * 2
        x = 0.25 * S
        y = (R[0][1] + R[1][0]) / S
        z = (R[0][2] + R[2][0]) / S
        w = (R[2][1] - R[1][2]) / S
    elif max(R[0][0],R[1][1],R[2][2]) == R[1][1]:
        S = math.sqrt(1.0 + R[1][1] - R[0][0] - R[2][2]) * 2
        x = (R[0][1] + R[1][0]) / S
        y = 0.25 * S
        z = (R[1][2] + R[2][1]) / S
        w = (R[0][2] - R[2][0]) / S
    else:
        S = math.sqrt(1.0 + R[2][2] - R[0][0] - R[1][1]) * 2
        x = (R[0][2] + R[2][0]) / S
        y = (R[1][2] + R[2][1]) / S
        z = 0.25 * S
        w = (R[1][0] - R[0][1]) / S

    # 归一化
    n = math.sqrt(x*x + y*y + z*z + w*w)
    x, y, z, w = x/n, y/n, z/n, w/n

    # 统一取 w >= 0（q 和 -q 表示同一个旋转）
    if w < 0:
        x, y, z, w = -x, -y, -z, -w

    return [x, y, z, w]

def invert(R,t):
    Rt = [[0.0]*3 for _ in range(3)]
    for i in range(3):
        for j in range(3):
            Rt[i][j] = R[j][i] 
    ti = [-v for v in mat_vec(Rt,t)]
    return Rt,ti
def pose_dict(R,t):
    t_new = [round(v,6)+0.0 for v in t]
    ans = {}
    xyzw = R_to_quat(R)
    rpy = R_to_rpy(R)
    ans['xyz'] = t_new
    ans['quat_xyzw'] = [round(v,6)+0.0 for v in xyzw]
    ans['rpy'] = [round(v,6)+0.0 for v in rpy]
    return ans
def solve_case(inp,joints,chain):
    q = inp['joint_state'] or {}
    R_link,t_link = fk(joints,chain,q)
    obj = inp['scene_object_in_base_footprint'] or {}
    R_obj = rpy_to_R(*(obj['rpy'] or [0.0,0.0,0.0])) 
    t_obj = list(obj.get('xyz') or [0.0,0.0,0.0])
    R_inv,t_inv = invert(R_link,t_link)
    R_lo = mat_mul(R_inv,R_obj)
    t_lo = [t_inv[i] + mat_vec(R_inv,t_obj)[i] for i in range(3)]
    return {
        'id': inp.get('id'),
        'objects_link_in_base_footprint': pose_dict(R_link,t_link),
        'scene_object_in_objects_link': pose_dict(R_lo,t_lo)
    }

def main():
    joints = load_joint('/home/yubin0813/bajie-match/src/question2_project/model/bajie_robot.urdf')
    A = [[1,1,1],[1,1,1],[1,1,1]]
    B = [[1,2,3],[4,5,6],[7,8,9]]
    I = [[1,0,0],[0,1,0],[0,0,1]]
    L = [1,1,1]
    # for name,j in joints.items():
    #     print(name, j['type'], j['parent'], '->', j['child'])
    # print(len(joints))
    # print(joints['object_joint'])
    chain = build_chain(joints)
    # print(len(chain), all(name in joints for name in chain))
    # for i in chain:
    #     print(i,end='->')
    # print(mat_mul(B,I))
    # print(mat_vec(B,L))
    # print(mat_vec(axis_angle_R([0,0,1], math.pi/2), [1,0,0]))
    # print(mat_vec(rpy_to_R(0, 0, 0), [1,2,3])) 
    # print(mat_vec(rpy_to_R(0, 1.5708, 0), [0,0,1]))             # ≈ [1, 0, -3.67e-6]
    # print(mat_vec(axis_angle_R([0,0,1], math.pi/2), [1,0,0]))   # ≈ [0, 1, 0]
    # print(mat_vec(axis_angle_R([0,0,2], math.pi/2), [1,0,0]))
    # R, t = fk(joints, chain, {})

    # print([round(v, 6) for v in R_to_rpy(R)])

    # print([round(v, 6) for v in R_to_quat(R)])

    # R2 = rpy_to_R(*R_to_rpy(R))
    # print(max(abs(R2[i][j] - R[i][j]) for i in range(3) for j in range(3)))
 

    # # 非零姿态也测一次
    # R3, _ = fk(joints, chain, {'joint2': 2.7925, 'joint3': 1.7454, 'joint5': -2.2689})
    # R4 = rpy_to_R(*R_to_rpy(R3))
    # print(max(abs(R4[i][j] - R3[i][j]) for i in range(3) for j in range(3)))   # < 1e-12
    cases = [
    {'id': 'case_zero',
     'joint_state': {},
     'scene_object_in_base_footprint': {'xyz': [0.5, -0.5, 0.3], 'rpy': [0, 0, 0]}},

    {'id': 'case_arm',
     'joint_state': {'lift_joint': 0.2, 'joint1': 0.4, 'joint2': -0.5,
                     'joint3': 0.3, 'joint4': 0.2, 'joint5': -0.4, 'joint6': 0.6},
     'scene_object_in_base_footprint': {'xyz': [0.8, 0.2, 0.5], 'rpy': [0.3, -0.2, 1.1]}},

    {'id': 'case_folded',
     'joint_state': {'joint2': 2.7925, 'joint3': 1.7454, 'joint5': -2.2689},
     'scene_object_in_base_footprint': {'xyz': [0.4, 0.1, 0.05], 'rpy': [0.0, 0.0, 1.57]}},

    {'id': 'case_origin',
     'joint_state': {'lift_joint': 0.2},
     'scene_object_in_base_footprint': {'xyz': [0.0, 0.0, 0.0], 'rpy': [0.0, 0.0, 0.0]}},
    ]
    for c in cases:
        print(json.dumps(solve_case(c, joints, chain), ensure_ascii=False))


    # q = R_to_quat(R3)
    # print(math.sqrt(sum(v*v for v in q))) 
if __name__ == '__main__':
    main()