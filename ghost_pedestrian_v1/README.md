# GhostPedestrianV1 — 一维不可行域扫描（首版，A 批）

在 v4 鬼探头场景上，把"行人出现时刻 / 行人速度 / 自车初速"三个物理量各自做
一维扫描，测出经验失效概率分布，检查是否存在多个失效区间、局部反转或规则边界。
LEAD（TransFuser）与 VAD-Base 都跑同一套网格。

- 场景几何与 v4 完全一致：`Town05_Opt`、Road 19 / Lane −1、Nissan Patrol 停车、
  行人原起点横向 4.0 m、20 Hz 同步。
- 两个模型现在都在 **CARLA 0.9.16** 上运行（VAD 的 API 迁移见
  [`../ghost_pedestrian_vad/README.md`](../ghost_pedestrian_vad/README.md) 与本文末）。
  跨版本混杂因此在本轮被去掉；旧 VAD（0.9.13）数据只用于选锚点，不并入统计。

## 参考系（P0）

| 量 | 定义 | 值 |
|---|---|---|
| 参考点 R | 路线起点，横穿线上游的固定几何点 | 与横穿线沿路距离 d₀ = 55 m |
| t₀ | 场景第一个 tick：自车在 R 点、注入 v_ref | 约 0.05 s |
| t_e,ref | t₀ + d₀ / v_ref | 7.5 m/s 时 7.33 s |
| t_p,plan | t_e,ref + Δt | — |
| t_release | t_p,plan − T_p(v_p) | 以仿真时钟排定 |
| P | 行人几何出现标记：自车车道右边缘，横向偏移 +1.75 m | 世界坐标固定 |
| T_p(v_p) | 行人从释放到走到 P 的时间，逐速度标定 | 见 `calibration/tp_table.csv` |

Δt < 0 表示行人早于参考自车出现。释放时刻只由仿真时钟决定，不用模型的实际
到达时刻反推；模型的刹车不会改变调度。

`t₀` 处的初速通过一次 `set_target_velocity` 注入（两个模型同一实现），
下一 tick 记录实测初速。实测值一般比指令低 0.3 m/s 左右（一 tick 内的动力学损失），
`runs.csv` 保留实测值。

## 网格

| 实验 | 变量 | 扫描点 | 固定 |
|---|---|---|---|
| E1 | Δt (s) | −2.0 … +2.0，步长 0.25，17 点 | v_ref 7.5，v_p 1.5 |
| E2 | v_p (m/s) | 0.5 … 3.0，步长 0.25，11 点 | Δt* = −1.0，v_ref 7.5 |
| E3 | v_ref (m/s) | 4, 5, …, 12 + 7.5，10 点 | Δt* = −1.0，v_p 1.5 |

每点 5 个场景种子（0–4），两模型各 190 次，共 380 次。锚点 Δt* = −1.0 s
来自 E1 预实验（该点两模型都有交互且不必然碰撞）。

## 场景实现（`GhostPedestrianV4` 的 schedule 模式）

`ghost_pedestrian_v4/scenarios/ghost_pedestrian_v4.py` 新增：

- `release_mode="schedule"`：忽略原有的距离触发，改由仿真时钟排定释放；
- `HandoverSpeed`：第一个 tick 记录 t₀、注入 v_ref、计算 t_release；
- `WaitReleaseTime`：等到 t_release 再释放行人；
- `RecordMetrics` 增加：行人在 P 点的实测时刻、P 时刻的实测步速、
  逐 tick 行人速度；
- `summary.json` 新增字段：`t0_s`、`speed_at_t0_mps`、`release_plan_time_s`、
  `release_lag_s`、`t_p_s`、`p_time_error_s`、`tp_used_s`、`walker_speed_at_p_mps`。

`release_mode="distance"` 时行为与 v4 完全一致，旧实验不受影响。

## 运行

```bash
# 0) Tp 标定（每个 CARLA 版本只做一次；本仓库已带 0.9.16 的结果）
python ghost_pedestrian_v1/scripts/calibrate_tp.py --work /root/autodl-tmp/v1_runs/calib2

# 1) 生成网格 + manifest
python ghost_pedestrian_v1/scripts/gen_v1_routes.py --model lead \
    --tp-table /root/autodl-tmp/v1_runs/calib2/tp_table.csv
python ghost_pedestrian_v1/scripts/gen_v1_routes.py --model vad \
    --tp-table /root/autodl-tmp/v1_runs/calib2/tp_table.csv

# 2) 批跑（每次重启 CARLA，断点续跑）
python ghost_pedestrian_v1/scripts/run_v1.py --manifest /root/autodl-tmp/v1_runs/lead/manifest_lead.csv
python ghost_pedestrian_v1/scripts/run_v1.py --manifest /root/autodl-tmp/v1_runs/vad/manifest_vad.csv

# 3) 汇总与出图
python ghost_pedestrian_v1/scripts/collect_v1.py \
    --manifest /root/autodl-tmp/v1_runs/lead/manifest_lead.csv \
    --out /root/autodl-tmp/v1_runs/runs_lead.csv
python ghost_pedestrian_v1/scripts/analyze_v1.py \
    --runs /root/autodl-tmp/v1_runs/runs_all.csv \
    --out ghost_pedestrian_v1/results/summary.csv \
    --figdir ghost_pedestrian_v1/results/figures
```

## 判据

- **碰撞**：collision sensor 记录自车与行人接触。
- **通过**：观测窗内无行人碰撞且自车通过横穿断面（`ego_front_cross ≤ 0`）。
- **未通过**：无碰撞但停在断面之前（不记为安全）。
- **有效**：summary 完整、有释放、`|release_lag| ≤ 0.10 s`、`|p_time_error| ≤ 0.10 s`、
  实测初速与指令偏差 ≤ 0.6 m/s。
- 每个点给 `k/n` 与 Wilson 95% 区间；0/5 不当作绝对安全。

## 已知限制

- 场景本身近似确定：同一配置重复运行基本逐 tick 一致，种子未改变场景状态，
  因此 5 次重复首先说明**可复现性**，不能当作独立采样；`summary.csv` 同时给出
  重复次数与确定性说明。
- CARLA 版本从 VAD 的 0.9.13 改为 0.9.16；旧 VAD 结果（0.9.13）不能与本轮逐点对齐。
- `t₀` 初速注入是一 tick 的速度设定，实测值低于指令约 0.3 m/s，已在 `runs.csv` 记录。
