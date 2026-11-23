
import os
import pathlib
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
    
def mat_vec(A, v):
def rpy_to_R(r, p, y):
def axis_angle_R(axis, q):  

def main():
    joints = load_joint('/home/yubin0813/bajie-match/src/question2_project/model/bajie_robot.urdf')
    # for name,j in joints.items():
    #     print(name, j['type'], j['parent'], '->', j['child'])
    # print(len(joints))
    # print(joints['object_joint'])
    chain = build_chain(joints)
    print(len(chain), all(name in joints for name in chain))
    for i in chain:
        print(i,end='->')
if __name__ == '__main__':
    main()