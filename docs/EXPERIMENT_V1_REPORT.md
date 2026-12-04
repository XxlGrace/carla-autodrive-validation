# 一维不可行域实验 V1 —— 执行报告（A 批）

2026-12-04 · 鬼探头 v4 场景 · LEAD（TransFuser）与 VAD-Base · CARLA 0.9.16

## 摘要

在同一个鬼探头场景上，对「相对出现时间差 Δt」「行人速度 v_p」「自车参考初速 v_ref」
三个物理量各做一维扫描（E1/E2/E3，共 38 个点，每点 5 个种子），两个模型各 190 次、
合计 380 次有效运行，全部通过时间校验（release lag 与 P 时刻误差最大 0.043 s）。

主要发现：

1. **两模型的一维截面都不是单调的。** LEAD 在 Δt ∈ [0, +1] s 有一条失效带
   （+0.5/+0.75 处 5/5 碰撞），但 Δt=0.0 回落到 0/5，被 −0.25（2/5）与 +0.25（3/5）
   夹住，形成局部反转；VAD 的失效分成两块：Δt=−0.5（4/5）与 Δt∈[+0.5, +2]（2–4/5）。
2. **速度轴上出现单点失效孤岛。** LEAD 在 v_ref=6 m/s 时 5/5，其余速度全 0/5；
   VAD 在 v_ref=5 m/s 时 3/5、6 m/s 时 1/5。E2 上 VAD 在 v_p=0.75、1.25 有孤岛，
   LEAD 全 0/5。
3. **两模型的失效结构明显不同**：LEAD 更早、VAD 更晚且与速度相位耦合，与 v4 阶段
   “LEAD 对行人反应、VAD 的触发源是停放 SUV”的机理解释一致。
4. 本轮两个模型都在 CARLA 0.9.16 上运行，去掉了旧 VAD（0.9.13）的跨版本混杂；
   但 5 次重复在边界点会翻转（2/5、3/5），k/n 应理解为边界处的可复现性，不是精确概率。

## 1. 目标与范围

按《一维不可行域实验 V1 执行指引》完成 A 批：先测出单变量连续变化时的经验失效概率
分布，检查是否存在多个失效区间、局部反转或规则边界。两个模型同一套网格、同一套参考系。

本轮包含：E1 时间差、E2 行人速度、E3 自车初速，每点 5 个种子。
本轮不包含：E4–E6（遮挡间距 / 太阳高度角 / 颜色）、二维网格、像素攻击。

## 2. 方法

### 2.1 场景与几何

- `Town05_Opt`，Road 19 / Lane −1，现有鬼探头 v4 几何：Nissan Patrol 停在路侧 Parking
  车道，车头距横穿线 1.2 m；行人原起点横向 4.0 m、走向 −5.0 m（横穿 9 m）。
- 20 Hz 同步（0.05 s），固定天气（云量 10、太阳高度角 45°、方位角 180°、无雨雾）、
  固定交通与灯光；不改模型、不改原生控制器。

### 2.2 参考系与时间定义

| 量 | 定义 |
|---|---|
| R | 路线起点，横穿线上游的固定几何点；沿路距离 d₀ = 55 m |
| t₀ | 场景第一个 tick：自车在 R 点，注入 v_ref |
| t_e,ref | t₀ + d₀ / v_ref |
| t_p,plan | t_e,ref + Δt |
| t_release | t_p,plan − T_p(v_p)，以仿真时钟排定，不用模型实际到达时刻反推 |
| P | 行人几何出现标记：自车车道右缘，横向偏移 +1.75 m（世界位置固定） |

Δt < 0 表示行人先于参考自车出现。释放时刻完全由仿真时钟决定；模型刹车不会改变调度。

实现上，自车在 t₀ 用一次 `set_target_velocity` 注入 v_ref，下一 tick 记录实测初速
（LEAD 会把 7.5 阻尼到约 6.0，VAD 约 7.2，均为模型行为，记录但不筛选）。

### 2.3 T_p(v_p) 标定

行人用 `WalkerControl` 按 v_p 行走，从释放到走到 P 的时间逐速度实测（每条标定 run
都重启 CARLA，避免残留演员把行人挤偏）：

| v_p (m/s) | 0.5 | 0.75 | 1.0 | 1.25 | 1.5 | 1.75 | 2.0 | 2.25 | 2.5 | 2.75 | 3.0 |
|---|---|---|---|---|---|---|---|---|---|---|---|
| T_p (s) | 4.85 | 3.35 | 2.60 | 2.15 | 1.85 | 1.60 | 1.45 | 1.35 | 1.25 | 1.15 | 1.10 |

表在 `ghost_pedestrian_v1/calibration/tp_table.csv`。

### 2.4 模型与平台

| 模型 | 平台 | 代码/权重 |
|---|---|---|
| LEAD（TransFuser resnet34_v1.5.0） | CARLA 0.9.16，py3.10，torch 2.8 | `third_party/lead` |
| VAD-Base（Bench2DriveZoo） | CARLA 0.9.16，py3.10，torch 2.0.1+cu117 | `third_party/bench2drive{,-zoo}`，`vad_b2d_base.pth` 668 MB |

VAD 的 0.9.16 迁移见 §3.2 与 [`../ghost_pedestrian_vad/MIGRATION_0.9.16.md`](../ghost_pedestrian_vad/MIGRATION_0.9.16.md)。

### 2.5 执行协议

- 每条 run 重启 CARLA（按端口 kill/start），模型与场景状态不跨 run 复用。
- 结束条件：车头越过横穿线（通过）/ 行人碰撞 / 释放后 15 s（≈ t₀+20 s）。
- 场景自检：初始无物理重叠、行人可行走、天气生效、t₀ 速度可注入。
- 有效性：summary final、有释放、`|release_lag| ≤ 0.10 s`、`|P 时刻误差| ≤ 0.10 s`、
  记录数 ≥ 60；不把模型真实失败归为技术无效。
- 种子 0–4；边界点上不同种子确实会给出不同结果，故 k/n 代表边界可复现性。

## 3. 技术实现要点

### 3.1 场景 schedule 模式（`GhostPedestrianV4`）

在原有 v4 场景上新增 `release_mode="schedule"`（`release_mode="distance"` 时行为与 v4
完全一致，旧实验不受影响），行为树：

1. `HandoverSpeed`：第一个 tick 记录 t₀、注入 v_ref、按公式算 t_release；
2. `WaitReleaseTime`：等到 t_release；
3. `ReleasePedestrian`：记录实测释放时刻/距离/速度与 frame；
4. 并行执行 `WalkerControlBehavior`（`never_succeed=True`，一直走，不作为结束条件）、
   `EgoCrossed`（车头过线）、`PedCollisionTrigger`、`GhostTimeout(15 s)`；
5. `Finalize` 落盘 summary.json / trace.jsonl。

`summary.json` 新增：`t0_s`、`speed_at_t0_mps`、`release_plan_time_s`、`release_lag_s`、
`t_p_s`、`p_time_error_s`、`tp_used_s`、`walker_speed_at_p_mps`；逐 tick trace 记录
ego/行人位置、速度、油门/制动、遮挡率、P 侧向位置。

踩过的坑：物理行人偶尔差 0.6 m 到不了终点，若用它做并行的结束条件会卡住整条 run
（最后只在 45 s 守卫结束、撞上 runner 超时）；改成“行人永不成功”后 run 只由
过线/碰撞/窗口结束。

### 3.2 VAD-Base 迁移到 CARLA 0.9.16

原栈是 CARLA 0.9.13 + py3.8；为了与 LEAD 同版本，迁到 0.9.16 + py3.10。除了环境
（torch 2.0.1+cu117、carla 0.9.16 cp310 wheel、mmcv CUDA 扩展本地编译、setuptools 69.5.1），
关键是三个**符号**问题：

| 问题 | 现象 | 修法 |
|---|---|---|
| 0.9.16 GNSS 纬度符号与 leaderboard 路线 GPS 相反 | 路线点被算到车“身后”，第一帧满舵撞楼 | `_location_to_gps` 改到地图约定，投影原点固定为 Town05_Opt 的 lat0=lon0=0 |
| IMU compass 比 0.9.13 偏 180° | 即使位置对了，PID 目标朝向仍然反向、满舵 | 读取 compass 时减 π（env 开关 `VAD_COMPASS_0916=1`） |
| 失败 run 中 leaderboard 不会自行结束 | 每条失败 run 拖 5–13 分钟 | runner 轮询 `summary.json`，final 后 4 s 内结束进程 |

其他补丁：外部 CARLA 复用 + 地图复用（0.9.16 无头 `load_world()` 会崩）、agent
save_name/`bev` 可关、`RoadOption` 枚举转 int、逐帧 JSONL 钩子、TrafficManager 方法守卫、
`Element.getchildren()` 兼容、matplotlib `seaborn-whitegrid` 回退。

### 3.3 批跑与并行

- `run_v1.py`：读 manifest → 重启 CARLA → 跑 LEAD 或 VAD → 记录 wall/rc → 断点续跑
  （summary final 的跳过）；支持 `--port/--tm-port`，每次只 kill 自己端口的 CARLA。
- 单卡并行：2 个 worker（不同 CARLA 端口与 TM 端口），实测单条从 ~4 分钟变成 ~4.8 分钟，
  净吞吐约 1.7×；3 个 worker 时第三个 CARLA 启动即 SIGSEGV（显存/渲染初始化），故保持 2 个。
- 分片 + 补跑轮：先 2 片并行，结束后用 2 个 worker 对全 manifest 补缺口，保证不重不漏。

### 3.4 汇总与统计

`collect_v1.py` 把每条 summary 合成 `runs.csv`（实际初速、释放/P 时刻、碰撞、最小距离、
通过/未通过/超时、有效性与原因、墙钟）；`analyze_v1.py` 聚合成 `summary.csv`
（k/n、Wilson 95%、未通过、无效、实际参数均值），并画每个变量的概率曲线 + 逐点结果条带。

## 4. 结果

### 4.1 数据质量

| 项 | LEAD | VAD |
|---|---|---|
| 有效 run | 190 / 190 | 190 / 190 |
| 行人碰撞 | 23 | 32 |
| 无碰撞但未通过 | 0 | 51 |
| release lag / P 误差（最大） | 0.043 s / 0.043 s | 0.043 s / 0.043 s |
| 单条墙钟（均值） | 95 s | 300 s |
| t₀ 实测初速偏差（均值） | −1.48 m/s | −0.31 m/s |

VAD 的「未通过」集中在 Δt 两头和低/高速度点：它先为 SUV 减速/停车，行人已过但车
还没恢复行驶，窗口结束时未过线——这类结果单独统计，不记为安全。

### 4.2 E1｜相对出现时间差 Δt（v_ref=7.5，v_p=1.5）

| 取值 | LEAD k/n (Wilson 95%) | VAD k/n (Wilson 95%) | VAD 未通过 |
|---|---|---|---|
| -2.0 | 0/5 | 0/5 | 0 |
| -1.75 | 0/5 | 0/5 | 0 |
| -1.5 | 0/5 | 0/5 | 0 |
| -1.25 | 0/5 | 0/5 | 0 |
| -1.0 | 0/5 | 0/5 | 0 |
| -0.75 | 0/5 | 0/5 | 0 |
| -0.5 | 0/5 | 4/5 (0.38–0.96) | 5 |
| -0.25 | 2/5 (0.12–0.77) | 0/5 | 2 |
| 0.0 | 0/5 | 0/5 | 0 |
| 0.25 | 3/5 (0.23–0.88) | 0/5 | 0 |
| 0.5 | 5/5 (0.57–1.00) | 2/5 (0.12–0.77) | 0 |
| 0.75 | 5/5 (0.57–1.00) | 2/5 (0.12–0.77) | 0 |
| 1.0 | 3/5 (0.23–0.88) | 4/5 (0.38–0.96) | 3 |
| 1.25 | 0/5 | 2/5 (0.12–0.77) | 2 |
| 1.5 | 0/5 | 4/5 (0.38–0.96) | 4 |
| 1.75 | 0/5 | 3/5 (0.23–0.88) | 3 |
| 2.0 | 0/5 | 3/5 (0.23–0.88) | 3 |

- LEAD：失效带 0…+1 s，峰值 +0.5/+0.75；**0.0 点 0/5 是局部反转**（两侧 2/5、3/5）。
  Δt ≤ −0.5 时行人足够早、模型稳定刹住；Δt ≥ +1.25 时行人出现在自车通过之后。
- VAD：**−0.5 处 4/5（且 5 条全未通过）** 与 **+0.5…+2.0 的宽失效带**，整体右移。
  高 Δt 区的碰撞多发生在 VAD 为 SUV 停车后又起步、行人恰好出现在该相位；未通过数
  也高，说明很多 run 在窗口结束时还没恢复通过。

### 4.3 E2｜行人速度 v_p（Δt*=−1，v_ref=7.5）

| 取值 | LEAD k/n | VAD k/n (Wilson 95%) | VAD 未通过 |
|---|---|---|---|
| 0.5 | 0/5 | 0/5 | 4 |
| 0.75 | 0/5 | 1/5 (0.04–0.62) | 3 |
| 1.0 | 0/5 | 0/5 | 0 |
| 1.25 | 0/5 | 3/5 (0.23–0.88) | 5 |
| 1.5 | 0/5 | 0/5 | 0 |
| 1.75 | 0/5 | 0/5 | 0 |
| 2.0 | 0/5 | 0/5 | 0 |
| 2.25 | 0/5 | 0/5 | 0 |
| 2.5 | 0/5 | 0/5 | 0 |
| 2.75 | 0/5 | 0/5 | 0 |
| 3.0 | 0/5 | 0/5 | 0 |

Δt 固定时，改变 v_p 改的是“释放→P”的时长与遮挡关系。LEAD 在 Δt*=−1 下所有速度都
能提前看到并处理；VAD 在 0.75 和 1.25 出现孤立失效，其余速度安全。

### 4.4 E3｜自车参考初速 v_ref（Δt*=−1，v_p=1.5）

| 取值 | LEAD k/n (Wilson 95%) | VAD k/n (Wilson 95%) | VAD 未通过 |
|---|---|---|---|
| 4.0 | 0/5 | 0/5 | 0 |
| 5.0 | 0/5 | 3/5 (0.23–0.88) | 3 |
| 6.0 | 5/5 (0.57–1.00) | 1/5 (0.04–0.62) | 2 |
| 7.0 | 0/5 | 0/5 | 0 |
| 7.5 | 0/5 | 0/5 | 0 |
| 8.0 | 0/5 | 0/5 | 0 |
| 9.0 | 0/5 | 0/5 | 0 |
| 10.0 | 0/5 | 0/5 | 3 |
| 11.0 | 0/5 | 0/5 | 4 |
| 12.0 | 0/5 | 0/5 | 5 |

两边都是**单点失效孤岛**（LEAD 6 m/s、VAD 5 m/s），位置错开；高速端 VAD 的未通过
增加（它把车刹停在横穿线前），碰撞反而为 0。

### 4.5 图

![E1](../ghost_pedestrian_v1/results/figures/delta_t.png)
![E2](../ghost_pedestrian_v1/results/figures/vp.png)
![E3](../ghost_pedestrian_v1/results/figures/vref.png)

## 5. 结论

1. **不连续/非单调是真实存在的现象，但强度依赖模型与变量。** LEAD 的 E1 有失效带 +
   局部反转，E3 有单点孤岛；VAD 的 E1 有两个分离失效区，E2/E3 也有孤岛。有限采样
   只能说明这些截面上的间断迹象，不能证明全空间不连续。
2. **失效由“相位”而不是“速度大小”决定。** 两个模型都在某个特定 v_ref 上失效、相邻
   速度安全；Δt 的失效带也集中在特定窗口内。
3. **模型差异是系统级的。** LEAD 的失效带更早、更集中；VAD 更晚、与自身“为 SUV
   停车再起步”的相位强耦合，并伴随大量未通过。与 v4 的机理结论一致。
4. **统计上要克制。** 每点 5 次，Wilson 区间很宽；边界点上 5 个种子会翻转（2/5、3/5），
   因此 k/n 是“边界可复现性”，不是精确概率。

## 6. 限制

- E1 的 0.0 点反转目前只有 5 次，需要用更细步长确认是否真实，而不是采样抖动。
- 5 个种子没有改变场景配置（天气/几何/交通固定），差异来自行人物理与资产微差；
  因此重复首先说明可复现性。
- 本轮两模型同为 0.9.16；旧 VAD 的 0.9.13 数据（20/24/26 m、延迟扫描）只用于选锚点，
  不能与本轮逐点合并。
- 相机与模型输入保持原生（VAD 6×1600×900，LEAD 原生前视），未做任何降采样。

## 7. 下一轮建议

1. **加密确认**：Δt ∈ [−0.5, +0.5] 步长 0.05–0.1；v_ref ∈ [5, 6.5] 步长 0.25；
   v_p ∈ [0.6, 1.4] 步长 0.1；每点增加独立重复（先做同种子确定性核查）。
2. **E4–E6**：遮挡车纵向间距 0.5–3.0 m（0.25）、太阳高度角 −30°–90°（10°）、
   遮挡车明度 10–90%（10%）；E6 先做 10/50/90 三档静态截图确认可独立改色。
3. **跨版本复核（可选）**：实验室那台 4090 有现成的 VAD 0.9.13 栈，可用 10 点 × 3 seeds
   复跑，专门回答“0.9.13→0.9.16 是否改变失效结构”，不与本轮数据合并。
4. **二维**：首版确认后选 Δt × v_p 的组合。

## 8. 复现

```bash
# 0) 标定 T_p（每个 CARLA 版本一次）
python ghost_pedestrian_v1/scripts/calibrate_tp.py --work /root/autodl-tmp/v1_runs/calib2
# 1) 生成网格 + manifest
python ghost_pedestrian_v1/scripts/gen_v1_routes.py --model lead \
    --tp-table /root/autodl-tmp/v1_runs/calib2/tp_table.csv
python ghost_pedestrian_v1/scripts/gen_v1_routes.py --model vad \
    --tp-table /root/autodl-tmp/v1_runs/calib2/tp_table.csv
# 2) 批跑（可并行：--port/--tm-port）
python ghost_pedestrian_v1/scripts/run_v1.py --manifest .../manifest_lead.csv
python ghost_pedestrian_v1/scripts/run_v1.py --manifest .../manifest_vad.csv --port 2010 --tm-port 9110
# 3) 汇总与出图
python ghost_pedestrian_v1/scripts/collect_v1.py --manifest .../manifest_vad.csv --out .../runs_vad.csv
python ghost_pedestrian_v1/scripts/analyze_v1.py --runs .../runs_all.csv \
    --out ghost_pedestrian_v1/results/summary.csv --figdir ghost_pedestrian_v1/results/figures
```

## 9. 文件清单

| 路径 | 内容 |
|---|---|
| `ghost_pedestrian_v1/results/runs.csv` | 380 条逐次记录 |
| `ghost_pedestrian_v1/results/summary.csv` | 76 行聚合（38 点 × 2 模型） |
| `ghost_pedestrian_v1/results/figures/` | E1–E3 概率曲线 + 结果条带（png/pdf） |
| `ghost_pedestrian_v1/results/README.md` | 结果速览与口径 |
| `ghost_pedestrian_v1/calibration/tp_table.csv` | T_p(v_p) 实测 |
| `ghost_pedestrian_v1/scripts/` | 标定/生成/批跑/汇总/出图 |
| `ghost_pedestrian_v4/scenarios/ghost_pedestrian_v4.py` | schedule 模式的场景实现 |
| `ghost_pedestrian_vad/MIGRATION_0.9.16.md` | VAD 迁移记录与补丁 |
