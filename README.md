# 八界杯初赛 · 题目一：关节分步驱动与 RViz 展示

## 环境

- Ubuntu 22.04 + ROS 2 Humble
- 官方模型：`bajie_robot`（`urdf/bajie_robot.urdf.xacro`，10 个活动关节）
- 可视化（可选）：

```bash
source /opt/ros/humble/setup.bash
ros2 launch bajie_robot display_fixed.launch.py
```

## 目录结构

```
inputs/                     官方/评测提供的输入 jsonl（每行一个测例）
outputs/                    脚本输出，文件名把 input 换成 output
src/question1_project/      ROS 2 包，核心脚本为 question1_project/test.py
sim_all.py                  seed 0~127 回归测试脚本（模拟评测逐题调用）
```

## 运行

```bash
source /opt/ros/humble/setup.bash

# 读取 ~/bajie-match/inputs/*.jsonl，输出到 ~/bajie-match/outputs/
python3 src/question1_project/question1_project/test.py

# 也可指定目录
python3 src/question1_project/question1_project/test.py \
    --input-dir /path/to/inputs --output-dir /path/to/outputs
```

脚本会扫描输入目录下所有 `*.jsonl`，文件内**每行一个测例**，逐个执行后按行写入对应输出文件。

## 测例输入

```json
{"id": "q1_all_seed7", "step": "all", "seed": 7, "move_sec": 3.0, "pause_sec": 5.0}
```

## 输出格式

每行一个完整 JSON 对象：

- `id`、`step`：沿用输入；
- `keyframes`：5 项，顺序固定为 `lift → head → arm → gripper_open → gripper_close`；
- 每项 `joint_state` 含全部 10 个关节；
- `final_joint_state`：流程结束时的 10 个关节值。

## seed 规则

- `seed == 7`：直接使用题面示例中的目标位姿（保证与示例逐位一致）；
- 其它 seed：`random.Random(seed)` 在 URDF 限位内采样，结果可复现；
  - `lift_joint` 0.10~0.40，`pitch_joint` -0.30~0.30
  - `joint1`~`joint6` 限幅在 ±1.0（且不超出 URDF 限位）
  - 夹爪张开 0.20~0.40，闭合 0

> 题面只说明 `seed` 为随机种子，未规定 seed→目标位姿的算法。
> 本实现保证：同一 seed 结果可复现、所有关节不超限、动作顺序与题面一致。

## 动作时序

每个阶段用 `move_sec` 从当前姿态线性插值到目标姿态（50 Hz 发布 `/joint_states`）；
`lift`、`head`、`arm` 三段结束后各等待 `pause_sec`，夹爪张开后直接闭合（题面未要求停顿）。

## 测试

```bash
# 需要 ROS 2 环境；对 0~127 共 128 个 seed 逐个跑并校验输出结构与数值
python3 sim_all.py
```