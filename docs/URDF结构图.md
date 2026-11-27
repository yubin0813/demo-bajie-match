# 八界杯机器人 URDF 结构图

模型：`src/question2_project/model/bajie_robot.urdf`（由 `bajie_robot.urdf.xacro` 展开）
规模：**31 个关节、32 个 link**。

## 1. 完整结构树

![URDF 完整结构](img/urdf_tree.png)

```text
base_footprint
├── line_laser_down_joint (fixed) → line_laser_down_link
└── base_joint (fixed) → base_link
    ├── wheel_left_joint (fixed)   → wheel_left_link
    ├── wheel_right_joint (fixed)  → wheel_right_link
    ├── caster_left_joint (fixed)  → caster_left_link
    │   └── caster_left_joint2 (fixed) → caster_left_link2
    ├── caster_right_joint (fixed) → caster_right_link
    │   └── caster_right_joint2 (fixed) → caster_right_link2
    ├── caster_back_joint (fixed)  → caster_back_link
    │   └── caster_back_joint2 (fixed) → caster_back_link2
    ├── base_scan_joint (fixed)    → base_scan
    ├── infrared_joint (fixed)     → infrared_link
    └── lift_base_joint (fixed)    → lift_base_link
        └── lift_joint (prismatic, axis=0 0 1, 0~0.44) → lift_link
            ├── pitch_joint (revolute, axis=0 -1 0, ±3.14) → head_pitch_link
            │   ├── head_rgbd_joint (fixed)       → berxel_upper_base_link
            │   ├── head_wide_angle_joint (fixed) → head_wide_angle_link
            │   └── tof_top_joint (fixed)         → tof_top_link
            │       └── tof_joint (fixed) → royale_camera_optical_frame
            └── arm_base_joint (fixed) → arm_base_link
                └── joint1 (revolute, axis=1 0 0, ±3.12) → arm1_link
                    └── joint2 (revolute, axis=0 -1 0, ±3.12) → arm2_link
                        └── joint3 (revolute, axis=0 1 0, -2.77~3.47) → arm3_link
                            └── joint4 (revolute, axis=1 0 0, ±3.12) → arm4_link
                                └── joint5 (revolute, axis=0 -1 0, -3.12~2.61) → arm5_link
                                    └── joint6 (revolute, axis=0 0 1, ±3.12) → arm6_link
                                        ├── gripper_joint (fixed) → gripper_link
                                        │   ├── arm_finger_joint1 (revolute, axis=0 0 -1, 0~0.506) → gripper_left_link
                                        │   ├── arm_finger_joint2 (revolute, axis=0 0 1, 0~0.506) → gripper_right_link
                                        │   └── object_joint (fixed, rpy=0 -1.57 0) → objects_link
                                        └── gripper_rgbd_joint (fixed) → berxel_arm_base_link
```

颜色约定：

| 颜色 | 含义 |
|:--|:--|
| 蓝色 | 固定结构（底盘、升降基座、法兰、objects_link） |
| 绿色 | 升降链（`lift_base_link`、`lift_link`、`head_pitch_link`） |
| 橙色 | 六轴机械臂本体 |
| 紫色 | 传感器 / 相机 |
| 灰色 | 轮子、万向轮 |

线型约定：

| 线型 | 关节类型 |
|:--|:--|
| 虚线灰 | `fixed` |
| 实线橙 | `revolute` |
| 粗线绿 | `prismatic` |

## 2. 题二 / 题三用的那条链

`base_footprint → objects_link` 共 **12 个关节**，其中 7 个可动：

![机械臂链](img/urdf_arm_chain.png)

```text
base_footprint
  → [fixed] base_joint        → base_link
  → [fixed] lift_base_joint   → lift_base_link
  → [prismatic] lift_joint    → lift_link          (0 ~ 0.44 m, 沿 +Z)
  → [fixed] arm_base_joint    → arm_base_link
  → [revolute] joint1         → arm1_link          (axis +X)
  → [revolute] joint2         → arm2_link          (axis -Y)
  → [revolute] joint3         → arm3_link          (axis +Y)
  → [revolute] joint4         → arm4_link          (axis +X)
  → [revolute] joint5         → arm5_link          (axis -Y)
  → [revolute] joint6         → arm6_link          (axis +Z)
  → [fixed] gripper_joint     → gripper_link
  → [fixed] object_joint      → objects_link       (rpy = 0 -1.57 0)
```

要点：

- `objects_link` 的 `+X` 才是夹爪接近方向（`object_joint` 转了 −90°），`+Z` 是手指开合方向；
- 夹爪两个手指各有独立 revolute 关节，0 ~ 0.506 rad；
- `pitch_joint` 属于头部链，不在机械臂链上，不影响 TCP。

## 3. 重新生成

两份 `.dot` 源文件在同目录：

```bash
dot -Tpng -Gdpi=150 docs/img/urdf_tree.dot      -o docs/img/urdf_tree.png
dot -Tpng -Gdpi=170 docs/img/urdf_arm_chain.dot -o docs/img/urdf_arm_chain.png
```
