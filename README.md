# 八界杯创新挑战赛 · 初赛作品

本仓库为八界杯初赛三道题的作答：题一关节分步驱动与 RViz 展示、题二正向运动学与坐标变换、题三 Isaac Sim 触碰玩具。

## 一、作品信息

| 项 | 内容 |
|:--|:--|
| 作品名称 | 八界杯初赛作答（题目一 / 题目二 / 题目三） |
| 参赛者 / 团队 | `骆裕彬、闫家豪` |
| 作品版本 | 最新提交，见 `git log -1` |
| 作品仓库 | `https://atomgit.com/gcw_txvRMZg5/demo-bin-hao` |
| 实现状态 | 题一 ✅ 已完成；题二 ✅ 已完成；题三 ✅ 已完成（答案已生成） |
| 运行环境 | ROS 2 Humble，`ROS_DOMAIN_ID=8` |

### 1.1 功能与创新点

- **题一**：按题面顺序驱动升降、头部、六轴机械臂和夹爪，逐步记录 5 个关键帧和最终关节状态；launch 启动时先发 2 秒零位，RViz 立刻显示完整模型。
- **题二**：只用 Python 标准库实现 URDF 解析、正运动学、旋转矩阵/四元数互转和坐标系变换，附带 16 项自检，结果与官方示例逐位一致。
- **题三**：解析雅可比 IK + 逐步下探接触。`lift + joint1~6` 共 7 个自由度全部参与 IK，约束位置和完整姿态（夹爪接近方向竖直朝下、手指开合方向指向目标方位）；带离地间隙惩罚、关节限位和行程正则；9 组解析初值、每步 150 次迭代，单次 IK 约 1~2 s（原数值差分版 14~20 s）；高空转运后每步 4 mm 下探，按指力矩/下沉停滞判定接触；支持按测例覆盖参数；触碰题不闭爪；运行日志自动落盘。

### 1.2 代码规模

| 模块 | 文件 | 行数 |
|:--|:--|--:|
| 题一 | `src/question1_project/question1_project/q1.py` | 302 |
| 题二 | `src/question2_project/q2.py` | 404 |
| 题二核心（教学版） | `src/question2_project/q2_core.py` | 330 |
| 题二自检 | `src/question2_project/check_q2.py` | 148 |
| 题三 | `src/question3_project/q3.py` | 985 |
| 题一回归 | `sim_all.py` | 106 |
| 教学示例 | `examples/q1_core_demo.py`、`examples/q1_jump_demo.py` | 280 |
| **合计** | | **2555** |

## 二、目录结构

```text
.
├── README.md
├── sim_all.py                      # 题一 seed 0~127 回归测试
├── src/
│   ├── question1_project/          # 题一：rclpy 节点 + launch/rviz
│   │   ├── launch/display_fixed.launch.py
│   │   ├── launch/zero_joints.py   # 启动时发零位，先显示完整模型
│   │   ├── rviz/display_fixed.rviz
│   │   └── question1_project/q1.py
│   ├── question2_project/          # 题二：纯 Python，无 ROS 依赖
│   │   ├── q2.py                   # 核心 + 批量入口
│   │   ├── q2_core.py              # 去掉 I/O 的纯运动学内核 + 逐函数演示
│   │   ├── check_q2.py             # 自检
│   │   └── model/bajie_robot.urdf  # 官方模型展开文件
│   └── question3_project/          # 题三：Isaac Sim 触碰玩具
│       └── q3.py                   # 目标点 + 解析 IK + 逐步下探 + 答案
├── examples/                       # 题一教学示例（核心版 / 瞬移对照版）
├── inputs/                         # 官方测例（q1 / q2 / q3）
├── answers/                        # 逐测例作答结果（真实运行生成）
├── assets/                         # 各题终端日志、seed8 基线
├── docs/                           # 运行说明、变量表、结构图、讲解图
└── video/                          # q1.mp4（RViz）
```

### 2.1 文档索引

| 文档 | 内容 |
|:--|:--|
| [`docs/Q2运行说明.md`](docs/Q2运行说明.md) | 题二完整公式、符号说明、URDF 展开命令 |
| [`docs/变量表.md`](docs/变量表.md) | 题二变量与函数速查 |
| [`docs/Q2真机应用场景.md`](docs/Q2真机应用场景.md) | 运动学内核在真机上的五个落点 |
| [`docs/Q2讲解两张图.md`](docs/Q2讲解两张图.md) | 讲 Q2 用的两张图与讲解词 |
| [`docs/URDF结构图.md`](docs/URDF结构图.md) | 31 关节 / 32 link 的完整结构树 |
| [`docs/Q3运行说明.md`](docs/Q3运行说明.md) | 题三全部参数与调参建议 |
| [`docs/seed8_baseline.md`](docs/seed8_baseline.md) | 题一 seed 8 的基线数据与对照方法 |

`docs/img/` 下的图都由脚本生成，改完重跑即可：

```bash
python3 docs/img/make_q2_chain.py   # -> docs/img/q2_chain.png
python3 docs/img/make_q2_view.py    # -> docs/img/q2_view.png
```

脚本只依赖 `matplotlib`，中文字体自动找系统里的 Noto Sans CJK（需 `fonts-noto-cjk`）。

![Q2 关节链](docs/img/q2_chain.png)

![Q2 换坐标系](docs/img/q2_view.png)

## 三、环境与依赖

- Ubuntu 22.04 + **ROS 2 Humble**
- **Python 3.10+**（题二只用标准库：`json` / `math` / `xml.etree.ElementTree` / `argparse` / `glob`）
- 官方机器人模型：`bajie_robot`（URDF 仓库：<https://atomgit.com/ecovacs-bajie/ecovacs-bajie-urdf>）
  - 题一 RViz 需要安装该包；题二使用的是展开后的 `model/bajie_robot.urdf`，无需安装。
- 题三：Isaac Sim 4.5 + ROS 2 Bridge（`/joint_states`、`/actuator/motor/joint/ctrl`）
- **ROS 域 ID：本作品全部在 `ROS_DOMAIN_ID=8` 下验证**。题一、题三与 Isaac Sim 必须在同一个域；如果 8 与你现有环境冲突，改成其他值后**所有终端和 Isaac Sim 一起改**，不影响计算结果。

安装 `bajie_robot`（题一 RViz 用）：

```bash
mkdir -p ~/bajie_ws/src && cd ~/bajie_ws/src
git clone https://atomgit.com/ecovacs-bajie/ecovacs-bajie-urdf.git
cd ~/bajie_ws && colcon build --packages-select bajie_robot
source install/setup.bash
```

### 3.1 运行日志

三道题都会自动把 **stdout/stderr 同时写入日志文件**，失败、超时和 traceback 也会记录：

| 题目 | 默认日志 |
|:--|:--|
| 题一 | `assets/q1_run.log` |
| 题二 | `assets/q2_run.log` |
| 题三 | `assets/q3_run.log` |

- `--log-file <path>`：改日志路径；
- `--log-file ''`：关闭自动写文件，只打终端；
- 程序已经自己写文件，**不要再用 `> assets/xxx.log` 重定向到同一个文件**，否则会互相截断；
- 有测例失败时，进程退出码为 1。

## 四、题目一：关节分步驱动与 RViz 展示

**源码**：`src/question1_project/question1_project/q1.py`
**启动文件**：`src/question1_project/launch/display_fixed.launch.py`
**输入**：`inputs/q1_demo_input.jsonl`
**输出**：`answers/q1_demo_output.jsonl`

### 4.1 运行

需要两个终端，都在作品仓库根目录执行。

终端 A（RViz 可视化）：

```bash
source /opt/ros/humble/setup.bash
source ~/bajie_ws/install/setup.bash
ros2 launch src/question1_project/launch/display_fixed.launch.py
```

终端 B（驱动关节并写答案）：

```bash
source /opt/ros/humble/setup.bash
python3 src/question1_project/question1_project/q1.py

# 或编译后（setup.py 已注册入口点）
# ros2 run question1_project q1
```

也可指定目录：

```bash
python3 src/question1_project/question1_project/q1.py \
    --input-dir inputs --output-dir answers
```

说明：

- 本仓库的 `display_fixed.launch.py` 已修正官方 launch 的两个问题：`use_sim_time` 默认值不一致、`joint_state_publisher_gui` 与题一节点抢 `/joint_states`；因此**不再启动 GUI**，`/joint_states` 由题一脚本独占发布。
- 脚本只匹配 `q1*.jsonl`，不会误读题二/题三的输入。

### 4.2 输入与输出

输入：

```json
{"id": "q1_all_seed7", "step": "all", "seed": 7, "move_sec": 3.0, "pause_sec": 5.0}
```

输出每行一个 JSON：

- `id`、`step`：沿用输入；
- `keyframes`：5 项，顺序固定 `lift → head → arm → gripper_open → gripper_close`；
- 每项 `joint_state` 含全部 10 个关节（`lift_joint`、`pitch_joint`、`joint1`~`joint6`、`arm_finger_joint1/2`）；
- `final_joint_state`：流程结束时的 10 个关节值。

### 4.3 seed 规则

- `seed == 7`：使用题面示例中的目标值，保证与示例一致；
- 其它 seed：用 `random.Random(seed)` 在 URDF 限位内**确定性地**采样——同一个 `seed` 每次得到完全相同的目标值，不同 `seed` 得到不同目标；
  - `lift_joint` 0.10~0.40，`pitch_joint` -0.30~0.30；
  - `joint1`~`joint6` 限幅在 ±1.0 且不超出 URDF 限位；
  - 夹爪张开 0.20~0.40，闭合 0。

具体某个 seed 的采样结果可对照 [`docs/seed8_baseline.md`](docs/seed8_baseline.md)（seed 8 的完整目标值 + 复现命令 + diff 方法）。

### 4.4 动作时序

每个阶段用 `move_sec` 从当前姿态线性插值到目标姿态（50 Hz 发布 `/joint_states`）；
`lift`、`head`、`arm` 三段结束后各等待 `pause_sec`；夹爪张开后直接闭合。

### 4.5 教学示例

`examples/` 下是两个最小可跑版本，用于讲解「为什么要插值」：

| 文件 | 说明 |
|:--|:--|
| `q1_core_demo.py` | 只保留发话题 + 线性插值 + 五段动作，160 行 |
| `q1_jump_demo.py` | 和上面完全相同，唯一区别是不插值、每段只发目标帧 |

两个脚本轮流跑，RViz 里能直接看出「连续运动」和「啪地跳过去」的区别。运行前需关掉抢话题的滑块 GUI：

```bash
source /opt/ros/humble/setup.bash
pkill -f "[j]oint_state_publisher_gui"
python3 examples/q1_core_demo.py
```

### 4.6 回归测试

```bash
source /opt/ros/humble/setup.bash
python3 sim_all.py
```

对 0~127 共 128 个 seed 逐个运行并校验输出结构、关节集合、限位与 `final == 最后一帧`。

运行日志见 `assets/q1_run.log`。

## 五、题目二：正向运动学与坐标变换

**源码**：`src/question2_project/q2.py`（核心 + 批量入口）
**教学版核心**：`src/question2_project/q2_core.py`
**自检**：`src/question2_project/check_q2.py`
**输入**：`inputs/q2_demo_input.jsonl`
**输出**：`answers/q2_demo_output.jsonl`
**依赖**：仅 Python 标准库，**不需要 ROS**

### 5.1 运行

在作品仓库根目录执行：

```bash
python3 src/question2_project/q2.py
```

可选参数：

```bash
python3 src/question2_project/q2.py \
    --input-dir inputs --output-dir answers \
    --urdf src/question2_project/model/bajie_robot.urdf
```

想逐个函数看它做什么（讲解/答辩用）：

```bash
python3 src/question2_project/q2_core.py
```

`q2_core.py` 是 `q2.py` 去掉 JSONL 读写和 argparse 后的纯运动学内核，`main()` 会把 12 个函数逐个演示一遍并打印结果。

### 5.2 输入与输出

输入每行：`id`、`joint_state`（10 个关节值）、`scene_object_in_base_footprint`（物体在底盘系的 `xyz`/`rpy`）。

输出每行：`id`、`objects_link_in_base_footprint`、`scene_object_in_objects_link`，每个位姿含 `xyz` / `rpy` / `quat_xyzw`，保留 6 位小数。

### 5.3 实现思路

1. 解析官方 URDF，得到 31 个关节的 `type / parent / child / xyz / rpy / axis`；
2. 从 `objects_link` 沿 `parent` 回溯到 `base_footprint`，得到 12 个关节的运动链；
3. 沿链连乘变换：`T_i = Trans(xyz) · Rot(rpy) · Motion(q)`，得到夹爪在底盘系的位姿 `(R_link, t_link)`；
4. 物体位姿换到夹爪系：`T_obj_in_link = (T_link)⁻¹ · T_obj`；
5. 由旋转矩阵同时输出 `rpy` 与 `quat_xyzw`。

完整公式、符号说明与自检项见 [`docs/Q2运行说明.md`](docs/Q2运行说明.md)、[`docs/变量表.md`](docs/变量表.md)。

### 5.4 结果与自检

`demo_zero` 的输出与官方示例 6 位小数一致：

```text
objects_link_in_base_footprint:
  xyz       [1.103715, -0.062685, 0.629136]
  rpy       [0.0, 0.000832, 0.0]
  quat_xyzw [0.0, 0.000416, 0.0, 1.0]

scene_object_in_objects_link:
  xyz       [-0.603441, -0.437315, -0.329638]
  rpy       [0.0, -0.000832, 0.0]
  quat_xyzw [0.0, -0.000416, 0.0, 1.0]
```

自检：

```bash
python3 src/question2_project/check_q2.py
```

16 项检查，覆盖：官方示例一致性、无关关节不变性（`pitch_joint` / 手指）、`lift_joint` 纯 z 平移、`joint6` 只改姿态、往返变换可还原、`rpy`/四元数自洽、输出文件结构。

```text
[PASS] 题二自检全部通过
```

运行日志见 `assets/q2_run.log` 与 `assets/q2_selfcheck.log`。

### 5.5 模型结构

![URDF 完整结构](docs/img/urdf_tree.png)

31 个关节、32 个 link，但只有 7 个会动：`lift_joint`（升降，0~0.44 m）+ `joint1`~`joint6`（六轴）+ 两个手指。从 `base_footprint` 到 `objects_link` 的链长 12 个关节，其余是头部相机、轮子、万向轮等固定关节。

完整结构树与机械臂链见 [`docs/URDF结构图.md`](docs/URDF结构图.md)。

## 六、题目三：Isaac Sim 触碰玩具

- **源码**：`src/question3_project/q3.py`
- **输入**：`inputs/q3_demo_input.jsonl`（三个玩具测例）
- **输出**：`answers/q3_demo_output.jsonl`
- **依赖**：Isaac Sim 4.5 + ROS 2 Bridge

### 6.1 场景与桥接

1. 启动 Isaac Sim，打开官方场景 `scene/abr_scene.usd`；
2. `Window → Extensions` 启用 `isaacsim.ros2.bridge`；
3. 点击 **Play**，确认 `/joint_states` 有数据。

终端里确认（域 ID 与 Isaac Sim 一致，示例用 8）：

```bash
export ROS_DOMAIN_ID=8
source /opt/ros/humble/setup.bash
ros2 topic list | grep -E "joint|actuator"
ros2 topic hz /joint_states
```

### 6.2 运行

```bash
# 只规划、不动机器人
python3 src/question3_project/q3.py --dry-run

# 全部三个测例
python3 src/question3_project/q3.py

# 只跑一个
python3 src/question3_project/q3.py --only touch_toy_1
```

每个测例的流程：回初始位 → 7 维解析 IK（升降 + 6 臂，位置 + 姿态）→ 轨迹发布 → 高空转运 → 逐步下探到接触 → 读实际关节角 → 写答案。

触碰题不闭爪：闭爪容易把玩具推走。接触后只回退 3 cm，答案用接触瞬间的实际关节角。

三个玩具的物理性质不同，接触判据共用但参数可单独覆盖：

| 测例 | 玩具 | 说明 |
|:--|:--|:--|
| `touch_toy_1` | 魔方 | 硬质、底面平整 |
| `touch_toy_2` | 恐龙 | 硬玩具，碰到会滑移/翻倒 |
| `touch_toy_3` | 软玩具 | 会形变，下沉判据更敏感 |

### 6.3 输出

`answers/q3_demo_output.jsonl`，每行包含：

```json
{"id": "...", "final_joint_state": {...},
 "objects_link_in_base_footprint": {...},
 "scene_object_in_objects_link": {...}}
```

其中 `final_joint_state` 取的是触碰完成时 `/joint_states` 的**实际值**，不是指令值。

### 6.4 默认参数与按测例覆盖

默认行为：

| 项 | 默认值 |
|:--|:--|
| 升降高度 | 由 IK 自行求解（可用 `--lift` 固定） |
| `joint6` | 参与 IK（可用 `--fixed-joints` 固定） |
| 姿态约束 | 接近方向（objects_link +X）朝下 |
| 离地间隙 | 0.02 m |
| 下探目标 | 玩具中心（逐步下探，不额外抬高） |
| 下探步长 | 4 mm，最多 40 步 |
| 接触判据 | 指力矩 > 0.15 N·m，或连续两步下沉 < 0.8 mm |
| 升降先行 | 开（先抬升降，再动机械臂） |
| 高空转运 | 半径 0.40 m、高度 0.30 m |
| 接触后回退 | 3 cm |

单独调整某个玩具：

```bash
python3 src/question3_project/q3.py \
    --case-params '{"touch_toy_1": {"lift": 0.05}}'
```

完整参数说明见 [`docs/Q3运行说明.md`](docs/Q3运行说明.md)。

### 6.5 IK 求解细节

| 项 | 值 |
|:--|:--|
| 参与 IK 的关节 | `lift_joint` + `joint1`~`joint6`，共 7 个 |
| 约束 | 位置（3）+ 完整姿态（3） |
| 姿态约束内容 | 接近方向竖直朝下、手指开合方向指向目标方位 |
| 多起点 | 9 组解析初值（初始解 + 3 个升降高度 + 3 个 joint1 方位偏置 + 2 个 joint2 展开偏置） |
| 每步迭代 | 150 次 |
| 单次耗时 | 约 1~2 s（原数值差分版 14~20 s） |
| 收敛精度 | 位置误差 0.00~0.10 mm，姿态倾斜 0.00~0.11° |

实跑日志（`assets/q3_run.log`）：

```text
IK err = 0.00 mm, tilt = 0.11°, q = lift_joint=0.06, joint1=-0.53, joint2=0.03, ...
IK err = 0.10 mm, tilt = 0.00°, q = lift_joint=0.00, joint1=-0.14, joint2=0.44, ...
IK err = 0.00 mm, tilt = 0.11°, q = lift_joint=0.04, joint1=0.25, joint2=0.30, ...
```

`--dry-run` 只算 IK 不动机器人，约 2 s 出全部三个测例的规划结果（`assets/q3_dryrun.log`），适合在没有 Isaac Sim 的环境里验证算法。

## 七、材料说明

| 目录 | 内容 |
|:--|:--|
| `inputs/` | 官方测例，每行一个 JSON |
| `answers/` | 逐个测例的作答结果，由程序真实运行生成 |
| `assets/` | 各题完整终端 `.log`、seed8 基线 |
| `docs/` | 运行说明、变量表、结构图、讲解图 |
| `examples/` | 题一教学示例（核心版 / 瞬移对照版） |
| `video/` | 演示视频（单文件 ≤ 30 MB） |

视频清单：

| 文件 | 题目 | 内容 | 规格 |
|:--|:--|:--|:--|
| `video/q1.mp4` | 题一 | RViz 关节分步驱动 | 1920×1080，60 fps，50.7 s，7.7 MB |

题三视频因录制时 Isaac Sim 降帧、画面不理想，未放入仓库；复现方式见第 6 节。

## 八、复现步骤

1. 克隆本仓库，进入仓库根目录。
2. 题二（最快验证环境，无需 ROS）：`python3 src/question2_project/q2.py`，检查 `answers/q2_demo_output.jsonl`。
3. 题二自检：`python3 src/question2_project/check_q2.py`，应输出 `[PASS] 题二自检全部通过`。
4. 题一：按第 4.1 节启动 RViz 与驱动脚本，检查 `answers/q1_demo_output.jsonl`。
5. 题一回归（可选）：`python3 sim_all.py`。
6. 题三规划验证（无需 Isaac Sim）：`python3 src/question3_project/q3.py --dry-run`。
7. 题三实跑：按第 6 节启动 Isaac Sim 与 Bridge 后运行；升降默认交给 IK 求解，可用 `--lift` 或 `--case-params` 固定。
8. 视频：`video/q1.mp4`。

## 九、已知限制

- 题三答案需在 Isaac Sim + ROS 2 Bridge 环境下生成，仓库中的 `answers/q3_demo_output.jsonl` 为实跑结果；无仿真环境时只能用 `--dry-run` 验证 IK 规划部分。
- 题一 RViz 演示依赖官方 `bajie_robot` 包；本仓库已附带修正后的 launch 与 rviz 配置。
- 题二的 `model/bajie_robot.urdf` 由官方 xacro 展开得到，未改动任何 `origin`；生成命令见 [`docs/Q2运行说明.md`](docs/Q2运行说明.md)。
- 题三视频未收录（录制质量不达标），仅有题一视频。
- 题三的 IK 是解析雅可比 + 数值迭代，不是闭式解；极端位姿下可能落入局部极小，此时靠 9 组多起点兜底。

## 十、参考

- 比赛仓库：<https://atomgit.com/ecovacs-bajie/ecovacs-bajie-competition>
- URDF 资源：<https://atomgit.com/ecovacs-bajie/ecovacs-bajie-urdf>
- Isaac Sim 资源：<https://atomgit.com/ecovacs-bajie/ecovacs-bajie-sim>
