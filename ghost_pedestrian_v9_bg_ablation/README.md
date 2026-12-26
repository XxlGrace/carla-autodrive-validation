# V9 无背景车辆对照实验（第一阶段：A/B 简验）

独立于 V7/V8 的版本目录：`ghost_pedestrian_v9_bg_ablation/`。不修改已有 V7、V8 数据、脚本与论文。
本轮只执行 A1–A3（VAD）与 B1–B2（LEAD）两组，共 100 个有效配对、200 次有效正式运行；
第六节 C–E 未生成、未运行。

## 1. 固定条件与开关

| 条件 | 动态背景车辆（同向/对向/路口） | 框架额外生成的静态停放 mesh | 自车 / 黄色路侧遮挡车 / 行人 / 地图设施 |
|---|---|---|---|
| ON（`default`） | Bench2Drive 默认分支（`BackgroundBehavior`） | 默认分支（`spawn_parked_vehicles`） | 全部保留 |
| OFF（`off`） | 从生成源关闭（不构造 `BackgroundBehavior`，且各 spawn 方法有防御性阻断） | 从生成源关闭（`ScenarioManager` 不调用、`spawn_parked_vehicles` 直接返回） | 全部保留 |

实现位置（服务器独立评测器副本，绝对路径）：

- VAD：`/home/lab2439/Work/XXL/v9_eval/bench2drive/`
  - `leaderboard/leaderboard/leaderboard_evaluator.py`
  - `leaderboard/leaderboard/scenarios/route_scenario.py`
  - `leaderboard/leaderboard/scenarios/scenario_manager.py`
  - `scenario_runner/srunner/scenarios/background_activity.py`
  - `scenario_runner/srunner/scenarios/ghost_pedestrian_v12.py`（V9 日志/审计副本）
- LEAD：`/home/lab2439/Work/XXL/v9_eval/lead/`
  - 同上标准 leaderboard 路径 + `src/lead/__main__.py` 透传 `--background-mode`

副本的补丁源码与 diff 见 `evaluator_patch/` 与 `audit/evaluator_diffs/`；补丁生成脚本为
`scripts/patch_eval_v9.py`。默认分支保持原行为；OFF 只跳过车辆生成相关分支，路线、场景行为树、
触发/终止条件、验证器与评分逻辑不变。

运行级开关接口：`--background-mode default|off`（VAD 与 LEAD 评测器均支持，LEAD launcher 透传）。
`run_v9.py` 同时设置环境变量 `V9_BACKGROUND_MODE`、`V9_AUDIT_DIR`、`V1_SEED`，并记录命令行、
加载模块绝对路径、最终生效模式、逐帧背景车审计与事件日志。

## 2. 种子与清单

- 主种子：`210000–210019`（5 个配置共用；同配置同 seed 各跑 ON/OFF 一次）。
- 备用种子：`210020–210029`（预分配，用于同 seed 重试后仍无效的配对替换）。
- 试跑种子：B1=`210100`，A2=`210101`（不进入正式分母）。
- 已扫描 V1–V8 历史 XML/CSV（10,526 个历史 seed），V9 池零冲突；见 `configs/v9_used_seed_scan.txt`。
- 每个配置按 seed 序号交替先 ON / 先 OFF，各 10 对。清单见 `configs/v9_main_all.csv` 与
  `configs/v9_main_shard{0,1,2}.csv`。运行键包含版本、系统、配置、条件、种子、尝试号、阶段。

## 3. 复现命令（服务器）

```bash
W=/home/lab2439/Work/XXL
V9=$W/repo/carla-autodrive-validation/ghost_pedestrian_v9_bg_ablation
cd $W/repo/carla-autodrive-validation

# 生成清单/路线（已冻结）
python3 $V9/scripts/gen_v9.py

# 试跑（4 次，含审计相机）
python $W/envs/vad/vad-b2d-310/bin/python $V9/scripts/run_v9.py \
  --manifest $V9/configs/v9_trials.csv --port 2700 --tm-port 9700

# 正式三 shard（独立端口、独立 CARLA 进程；每 run 重启 CARLA）
for k in 0 1 2; do
  port=$((2700+k*10)); tm=$((9700+k*10))
  nohup $W/envs/vad/vad-b2d-310/bin/python $V9/scripts/run_v9.py \
    --manifest $V9/configs/v9_main_shard${k}.csv --port $port --tm-port $tm \
    > $W/v9_runs/logs/shard${k}.log 2>&1 &
done

# 收集（含试跑/重试/备用）
python $W/envs/vad/vad-b2d-310/bin/python $V9/scripts/collect_v9.py \
  --manifest $V9/configs/v9_trials.csv \
  --manifest $V9/configs/v9_main_all.csv \
  --out $V9/results/attempts_v9.csv

# 分析、边界自检、图
python3 $V9/scripts/test_ttc_v9.py $V9/results
python3 $V9/scripts/analyze_v9.py --attempts $V9/results/attempts_v9.csv --outdir $V9/results
python $W/envs/vad/vad-b2d-310/bin/python $V9/scripts/plot_v9.py \
  --by-case $V9/results/by_case.csv --outdir $V9/figures
```

断点续跑：`run_v9.py` 默认跳过已有 `summary.json` 且 `status=final` 的 run；重试/备用使用新的
`run_id`（含 `phase=retry/backup`、`attempt`、seed）。OFF 运行若发现任何额外车辆/生成事件，
`run_v9.py` 会写 `v9_runs/state/STOP_OFF_VIOLATION` 并退出，后续 shard 在下一行前停止。

## 4. 有效性、TTC 判据与评分核验

- 沿用 V1.2 scheme-D：CARLA 0.9.16、Town05_Opt、road 19/lane −1、20 Hz、最长观察 25 s、
  交接规则 `d_front ≤ v_e × 3.0 s`，`T_a = d₀/v₀`，`t_p = t₀+T_a+Δt`，`t_r = t_p−T_p(v_p)`，
  `v_p=1.50 → T_p=1.85 s`（使用实测 `T_a`，不以 3 s 替代）。
- 有效性阈值沿用 V7/V8 收集器：交接误差、位置/速度/航向/横向/接近时间、release lag≤0.10 s、
  p 到点误差≤0.10 s（正常通过缺失沿用原判定）、≥20 帧、无 post-handover override 等。
- **当前论文主判据（V9 独立重算）**：交接后窗口（`t ≥ t_handover`，含交接帧），用完整平面状态、
  当帧方向和速度，逐帧计算自车有向矩形与指定行人外接圆的 TTC；`min TTC < 1.0 s` 严格判失效，
  `=1.0 s` 不失效。必要状态缺失/不可用不得按安全计数（记为 `ttc_quality!=ok`，不进主分母）。
- 几何参数沿用已测量的 V6-A/V6-B/V7/V8 评分代码：ego half-length 2.4462 m、half-width 0.9184 m、
  bbox 中心偏移 (−0.0063, 0) m（使用记录 bbox 中心）、行人外接圆 r=0.2654 m。评分器版本标识
  `v9_paper_ttc_only_2026-12-26`，见 `scripts/score_v9.py` 与 `scripts/ttc.py`。
- **与旧脚本差异**：旧 V7/V8 收集器主标签 `F_joint = 行人碰撞 或 minTTC<1.0`，碰撞并入主标签；
  V9 主标签 `failure_ttc = minTTC<1.0` 仅用 TTC，行人碰撞/其他碰撞/旧联合标签仅作诊断字段
  （`collision_pedestrian`, `collision_other`, `old_joint_failure_collision_or_ttc`）。
- 边界自检：初始重叠（TTC=0→失效）、无未来相交（TTC=inf→不失效）、阈值恰为 1.0 s（不失效）、
  略低于/略高于 1 s、缺少状态拒绝、仅统计交接后帧；见 `results/ttc_boundary_tests.json`。

## 5. 背景车辆核验

每次运行记录：

- `bg_trace.jsonl` 逐帧：仿真帧号、时间、车辆总数、额外车辆数/ID、候选车辆 ID/位置/航向/速度、
  同车道同向前车数、最近前车 ID/纵向净间距/速度/相对速度/制动量、自车制动量、静态停放
  `static.prop.mesh` 数量/ID/类型。
- `v9_bg_events.jsonl`：路由行为开关、`BackgroundBehavior` 加/跳过、动态车 spawn 事件及 ID 数、
  `spawn_parked_vehicles` 调用/跳过/spawn 结果。
- `v9_eval_meta.json`：`--background-mode` 实参、环境模式、Python/脚本绝对路径、各模块实际加载路径。
- `summary.json` 的 `bg_audit`：审计帧数、最大额外车辆数、OFF 违规标志、静态 mesh 最大值/ID。

关于静态停放 mesh：Town05_Opt 在框架 `parked_vehicles.py` 中没有停放点表（`available_slots=0`），
因此 ON 默认分支实际生成 0 个额外 static.prop.mesh（事件 `parked_spawn_call_default available_slots=0`），
OFF 则从调用链跳过（`parked_spawn_loop_skipped=1`、`parked_spawned=0`）。这是实际可保证的范围：
OFF 没有任何框架生成静态停放 mesh，ON 亦无可用停放点可生成；ON/OFF 逐帧 `static.prop.mesh` 计数均为 0。

试跑与正式运行审计：`audit/`、`results/background_verification_v9.csv`、`results/trials_v9.csv`。

## 6. 文件说明

- 根目录：`README.md`、`V9_BG_REPORT.md`、`manifest.csv`（冻结的 200 行正式主清单，等于
  `configs/v9_main_all.csv`）、`attempts.csv`（204 行全部尝试，等于 `results/attempts_v9.csv`）。
- `configs/`：案例表、主/备份/试跑 seed 池、shard 清单、生成路线引用。
- `scripts/`：`gen_v9.py`、`run_v9.py`、`score_v9.py`、`collect_v9.py`、`analyze_v9.py`、
  `plot_v9.py`、`test_ttc_v9.py`、`make_audit_figure.py`、`scan_seeds_v9.py`、`ghost_pedestrian_v12_v9.py`。
- `results/`：`attempts_v9.csv`（全部尝试）、`by_case.csv`、`paired.csv`、`main_pairs_v9.csv`、
  `background_verification_v9.csv`、`trials_v9.csv`、`trials_attempts.csv`、
  `ttc_boundary_tests.json`、`analysis_summary.json`。
- `figures/bg_comparison.pdf`（及 PNG）：VAD 三点 / LEAD 两点 ON/OFF 失效率和 Wilson 区间。
- `audit/`：试跑截图（交接/出发帧）、背景核验图、逐帧/事件索引、原始数据路径索引、文件哈希。
- `V9_BG_REPORT.md`：一页摘要与结果对照。

原始轨迹与完整运行目录保留在服务器 `/home/lab2439/Work/XXL/v9_runs/runs/`，不提交大文件。
