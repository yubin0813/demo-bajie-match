# 题一 seed 8 基线数据

记录时间：2026-11-25
代码版本：`21d78ab`（`docs: 说明 seed 的可复现含义`）

## 输入

```json
{"id":"seed8_baseline","step":"all","seed":8,"move_sec":0.05,"pause_sec":0.0}
```

## 采样目标值（`targets_from_seed(8)`）

```text
lift_joint   0.16801175781431466
pitch_joint  0.27737702150062965
joint1      -0.7473382026982809
joint2       0.4096338457432158
joint3      -0.8296294638984947
joint4      -0.5051180301418299
joint5       0.9982570783251581
joint6      -0.5812047362221744
gripper_open 0.3283736870144214
```

## 复现命令

```bash
cd ~/bajie-match
python3 src/question1_project/question1_project/q1.py \
    --input-dir /tmp/seed8rec/inputs \
    --output-dir /tmp/seed8rec/out
```

输出保存在 `assets/seed8_baseline.jsonl`。

## 对照方法

用同一个输入再跑一次，直接 diff：

```bash
diff /tmp/seed8rec/out/q1_seed8_output.jsonl assets/seed8_baseline.jsonl
```

无输出即完全一致。若不一致，优先检查：

1. 输入文件里的 `seed` 是否仍为 8；
2. 是否换了代码版本（`git log -1`）；
3. 是否用了不同的 Python（`python3 --version`）。
