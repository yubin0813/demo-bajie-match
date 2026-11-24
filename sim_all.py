"""模拟比赛现场：seed 0..127 逐个跑题目一脚本并校验（适配 inputs/ + outputs/ 版本）。"""

import importlib.util
import json
import os
import subprocess
import sys
import time

HOME = os.path.dirname(os.path.abspath(__file__))
WORK = os.path.join(HOME, 'sim_test')
IN_DIR = os.path.join(WORK, 'inputs')
OUT_DIR = os.path.join(WORK, 'outputs')
SCRIPT = os.path.join(HOME, 'src/question1_project/question1_project/test.py')
NAMES = ['lift_joint', 'pitch_joint', 'joint1', 'joint2', 'joint3',
         'joint4', 'joint5', 'joint6', 'arm_finger_joint1', 'arm_finger_joint2']
LIMITS = {
    'lift_joint': (0.0, 0.44), 'pitch_joint': (-3.14, 3.14),
    'joint1': (-3.12, 3.12), 'joint2': (-3.12, 3.12), 'joint3': (-2.77, 3.47),
    'joint4': (-3.12, 3.12), 'joint5': (-3.12, 2.61), 'joint6': (-3.12, 3.12),
    'arm_finger_joint1': (0.0, 0.506), 'arm_finger_joint2': (0.0, 0.506),
}

spec = importlib.util.spec_from_file_location('q1mod', SCRIPT)
mod = importlib.util.module_from_spec(spec)
spec.loader.exec_module(mod)

os.makedirs(IN_DIR, exist_ok=True)
os.makedirs(OUT_DIR, exist_ok=True)
env = dict(os.environ)
env['ROS_LOG_DIR'] = os.path.join(WORK, 'roslog')
os.makedirs(env['ROS_LOG_DIR'], exist_ok=True)

in_path = os.path.join(IN_DIR, 'q1_demo_input.jsonl')
out_path = os.path.join(OUT_DIR, 'q1_demo_output.jsonl')

fails = []
t0 = time.time()
for seed in range(128):
    inp = {'id': f'q1_all_seed{seed}', 'step': 'all', 'seed': seed,
           'move_sec': 0.05, 'pause_sec': 0.0}
    with open(in_path, 'w') as f:
        f.write(json.dumps(inp) + '\n')
    if os.path.exists(out_path):
        os.unlink(out_path)
    try:
        r = subprocess.run([sys.executable, SCRIPT, '--input-dir', IN_DIR,
                            '--output-dir', OUT_DIR],
                           cwd=HOME, capture_output=True, text=True,
                           timeout=60, env=env)
    except subprocess.TimeoutExpired:
        fails.append((seed, 'timeout'))
        continue
    if r.returncode != 0 or not os.path.exists(out_path):
        fails.append((seed, 'exit', (r.stderr or '')[-300:]))
        continue
    try:
        out = json.loads(open(out_path).read().strip().split('\n')[0])
    except Exception as e:
        fails.append((seed, 'json', repr(e)))
        continue

    lift, pitch, arm, open_v = mod.targets_from_seed(seed)
    kfs = out.get('keyframes', [])
    problem = None
    if out.get('id') != inp['id']:
        problem = 'id mismatch'
    elif [k['name'] for k in kfs] != ['lift', 'head', 'arm', 'gripper_open', 'gripper_close']:
        problem = 'keyframe names/order'
    elif any(set(k['joint_state']) != set(NAMES) for k in kfs):
        problem = 'joint set'
    else:
        kf = {k['name']: k['joint_state'] for k in kfs}
        exp = {
            'lift': {'lift_joint': lift},
            'head': {'pitch_joint': pitch},
            'arm': dict(zip(['joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'joint6'], arm)),
            'gripper_open': {'arm_finger_joint1': open_v, 'arm_finger_joint2': open_v},
            'gripper_close': {'arm_finger_joint1': 0.0, 'arm_finger_joint2': 0.0},
        }
        for name, fields in exp.items():
            for n, v in fields.items():
                if abs(kf[name][n] - v) > 1e-6:
                    problem = f'{name}.{n}={kf[name][n]} expect {v}'
                    break
            if problem:
                break
        if not problem and abs(kf['head']['lift_joint'] - lift) > 1e-6:
            problem = 'head 段升降被改变'
        if not problem:
            for k in kfs:
                for n, v in k['joint_state'].items():
                    lo, hi = LIMITS[n]
                    if not (lo - 1e-9 <= v <= hi + 1e-9):
                        problem = f'{k["name"]}.{n}={v} 超限'
                        break
                if problem:
                    break
        if not problem:
            for n in NAMES:
                if abs(kf['gripper_close'][n] - out['final_joint_state'][n]) > 1e-6:
                    problem = 'final != last keyframe'
                    break
    if problem:
        fails.append((seed, problem))

    if seed % 16 == 0:
        print(f'progress {seed}/127 elapsed={time.time()-t0:.0f}s fails={len(fails)}', flush=True)

print(f'DONE seeds=128 elapsed={time.time()-t0:.0f}s fails={len(fails)}', flush=True)
for f in fails[:30]:
    print('FAIL', f, flush=True)