# V9 交接帧计分窗口离线复核报告

日期：2026-12-27（离线复核；未启动 CARLA，未写入原始运行目录，未修改 V9 原始结果与论文）
审计脚本：`ghost_pedestrian_v9_bg_ablation/audit_ttc_window/audit_ttc_window.py`
审计输入：`v9_runs/runs/` 下 200 个正式主实验运行（`configs/v9_main_all.csv` 的 200 行）的原始 `summary.json`、`trace.jsonl`、`trace_ext.jsonl`、`bg_trace.jsonl`。

## 1. 问题与复核结论摘要

- **问题确认**：`ghost_pedestrian_v12_v9.py:937` 写入 `trace_ext.jsonl` 的逐帧时间做了 `round(t, 5)`，不含帧号（`trace.jsonl` 与 `bg_trace.jsonl` 含 `frame`）；`summary.json` 的 `t_handover_s` 是未舍入的完整浮点时间（例如 `5.15000007674098`）。`score_v9.py:82-96` 原过滤条件为 `t >= float(t_handover) - 1e-9`，因此交接帧的 `5.15` 比 `5.15000007674098 - 1e-9` 小，200 次正式运行**全部**排除了交接帧，窗口起点由 `5.15 s` 推迟到下一帧 `5.2 s`（B2 两配置为 `5.1 → 5.15 s`），即统一晚 **+0.05 s**、少 **1 帧**。
- **对齐与状态核验**：200/200 运行的 `trace.jsonl`、`trace_ext.jsonl`、`bg_trace.jsonl` 行数一致；逐行 `t`/`phase` 对齐；交接行均能由 `trace.jsonl` 首个 `phase=interaction` 帧确定（前一行为 `warmup`，未误纳入初始化帧），且其 `frame` 与 `bg_trace.jsonl` 交接行 `frame` 逐一相等；交接行 `t` 与 `round(t_handover_s, 5)` 逐一相等；交接帧完整状态字段齐全。`trace_ext` 无帧号，因此以 `trace.jsonl` 帧号作为权威对应、以五位小数时间与 `bg_trace` 复核。
- **修正结果**：将交接帧纳入窗口（`h_idx..end`）后，**200/200 次运行的最小 TTC 不变、失效标签不变、各组失效次数与 H/L/U 分类不变**。原因是交接帧上行人尚未释放、处于起点且速度为 0，几何上 `TTC = +inf`（200/200 均为 `inf`），其进入窗口只把窗口起点改为真实交接帧时间、窗口帧数加 1；后续窗口终点与原观察期终止保持完全一致（200/200）。
- **对论文 IV-C.4 的影响**：**不影响 V9 论文 IV-C.4 已报告的任何失效次数、失效率、Wilson 区间、H/L/U 分类、配对计数或 ON/OFF 对比结论。** 修正前实现存在“窗口起点比声明晚一帧”的方法学偏差，但该偏差在实际数据上未改变任何标签或统计量。

## 2. 时间戳与交接帧对齐证据

| 检查项 | 结果 |
|---|---:|
| 正式主实验运行数 | 200 / 200 |
| `trace` 与 `trace_ext` 长度一致 | 200 / 200 |
| `trace` 与 `bg_trace` 长度一致 | 200 / 200 |
| `trace_ext` 与 `trace` 逐行 t/phase 对齐 | 200 / 200 |
| 交接行（首个 phase=interaction）存在 | 200 / 200 |
| 交接前一行为 phase=warmup（排除初始化帧） | 200 / 200 |
| 交接行 t == round(t_handover_s, 5) | 200 / 200 |
| 交接行 frame == bg_trace 同索引 frame | 200 / 200 |
| 交接帧完整 TTC 状态字段齐全 | 200 / 200 |
| 交接帧被原评分窗口排除 | 200 / 200 |
| 交接帧被修正窗口纳入 | 200 / 200 |
| 修正窗口起点 − 原窗口起点 = +0.05 s | 200 / 200 |
| 修正窗口帧数 − 原窗口帧数 = +1 | 200 / 200 |
| 修正前后观察窗口终点相同 | 200 / 200 |
| 原始 score_v9 标签/最小 TTC/窗口起点复现一致 | 200 / 200 |

数值细节：`t_handover_full_s - t_handover_round5_s` 在 `7.5996e-8` 至 `7.6741e-8 s` 之间；交接帧 `frame` 范围 1950–3869；160 次运行的交接帧 `t=5.15 s`、40 次（B2 ON/OFF）为 `5.1 s`；原窗口起点分别为 `5.2 s` / `5.15 s`，修正后分别为 `5.15 s` / `5.1 s`。

## 3. 修正前后逐组结果

判据保持不变：沿用 `score_v9.py` 的 `ttc_ego_ped` 几何求解（ego 2.4462×0.9184 m、中心偏移 −0.0063 m、行人外接圆 r=0.2654 m）、严格 `< 1.0 s` 判失效（`=1.0 s` 不失效）、观察期终点与终止条件不变；仅把窗口起点改为真实交接帧 `h_idx`（并排除其前所有帧）。分组规则不变：α=0.20，Wilson 95% 双侧区间，下界≥0.20 为 H、上界<0.20 为 L、否则 U。

| 配置 | 条件 | n | 修正前 k / 失效率 | 修正前 95% Wilson | 修正前标签 | 修正后 k / 失效率 | 修正后 95% Wilson | 修正后标签 | Δk |
|---|---|---:|---:|---|---:|---:|---|---|---:|
| A1 | ON | 20 | 2 / 10.00% | [2.79%, 30.10%] | U | 2 / 10.00% | [2.79%, 30.10%] | U | 0 |
| A1 | OFF | 20 | 0 / 0.00% | [0.00%, 16.11%] | L | 0 / 0.00% | [0.00%, 16.11%] | L | 0 |
| A2 | ON | 20 | 19 / 95.00% | [76.39%, 99.11%] | H | 19 / 95.00% | [76.39%, 99.11%] | H | 0 |
| A2 | OFF | 20 | 7 / 35.00% | [18.12%, 56.71%] | U | 7 / 35.00% | [18.12%, 56.71%] | U | 0 |
| A3 | ON | 20 | 0 / 0.00% | [0.00%, 16.11%] | L | 0 / 0.00% | [0.00%, 16.11%] | L | 0 |
| A3 | OFF | 20 | 2 / 10.00% | [2.79%, 30.10%] | U | 2 / 10.00% | [2.79%, 30.10%] | U | 0 |
| B1 | ON | 20 | 20 / 100.00% | [83.89%, 100.00%] | H | 20 / 100.00% | [83.89%, 100.00%] | H | 0 |
| B1 | OFF | 20 | 20 / 100.00% | [83.89%, 100.00%] | H | 20 / 100.00% | [83.89%, 100.00%] | H | 0 |
| B2 | ON | 20 | 0 / 0.00% | [0.00%, 16.11%] | L | 0 / 0.00% | [0.00%, 16.11%] | L | 0 |
| B2 | OFF | 20 | 20 / 100.00% | [83.89%, 100.00%] | H | 20 / 100.00% | [83.89%, 100.00%] | H | 0 |

全局：修正前 90/200 失效，修正后 90/200 失效（ON 41/100，OFF 49/100）；失效标签变化 **0/200**；最小 TTC 变化 **0/200**；`delta_min_ttc` 在所有有限最小值运行为 `0.000000000 s`（12 次前后均为 `inf` 的运行也保持不变）；交接帧本身成为最小 TTC 所在帧的运行 **0/200**（全部为 `inf`）。因此无需触发“先报告具体标签变化运行”的条件（`label_changes.csv` 仅有表头，无变化记录）。

## 4. V7、V8 论文计分流程代码核查（只核查代码，未重算其数据）

检查确认 V7、V8 与 V9 使用同一套时间记录与窗口过滤写法，存在相同的时间戳精度风险：

| 项目 | V7 | V8 | 证据 |
|---|---|---|---|
| 场景 trace_ext 逐帧时间 | `round(t, 5)`，无 frame 字段 | 同左 | `ghost_pedestrian_v12_v7.py:780` / `v8.py:780` |
| 场景 trace 含 frame | 是，`round(t,5), frame` | 是 | `ghost_pedestrian_v12_v7.py:736` / `v8.py:736` |
| summary t_handover_s | 未舍入 `self.handover_time` | 同左 | `ghost_pedestrian_v12_v7.py:333` / `v8.py:333` |
| 主参考 TTC 窗口过滤 | `t < th - 1e-9` | 同左 | `night_ttc.py:141`（`reference_ttcs`） |
| 离线重建 TTC 窗口过滤 | `ts[i] < th - 1e-9` | 同左 | `night_ttc.py:107`（`offline_ttcs`） |
| 矩形 TTC 敏感窗口过滤 | `t < th - 1e-9` | 同左 | `collect_v7.py:82` / `collect_v8.py:82`（`rect_ttcs`） |
| 收集器调用 | `th = d["t_handover_s"]; T.reference_ttcs(ext, float(th))` | 同左 | `collect_v7.py:229,240` / `collect_v8.py:229,240` |

结论：V7/V8 的 `trace_ext.jsonl` 同样无帧号、时间同样是五位小数，而 `summary.json` 的 `t_handover_s` 是完整浮点；其 `reference_ttcs`、`offline_ttcs`、`rect_ttcs` 均使用相同 `th - 1e-9` 过滤，因此同样可能将交接帧排除在计分窗口外。按任务要求本次仅报告该代码核查结果，**不重算、不改写 V7/V8 原始实验数据或论文**；是否需要在 V7/V8 上做同样的离线数值复核应由作者另行决定。

## 5. 交付文件与复现

- `audit_ttc_window.py`：独立只读审计脚本（当前目录运行；默认读取 `configs/v9_main_all.csv` 与 `results/attempts_v9.csv`，输出到本目录）。
- `per_run_ttc_window_audit.csv`：200 行逐运行对照，含交接帧对齐字段、交接帧 TTC、修正前/后窗口起止、窗口帧数、修正前/后最小 TTC/时间/帧号、失效标签、最小 TTC 变化与标签变化字段。
- `by_case_before_after.csv`：10 个配置×条件组修正前后 k/n、失效率、Wilson、H/L/U 与变化计数。
- `label_changes.csv`：标签变化清单（本次为零变化，仅表头）。
- `alignment_checks.json`：对齐、交接状态、复现与全局摘要。
- 原始 `v9_runs/runs/` 与 `results/` 未被本审计写入或覆盖；未启动 CARLA；未修改论文正文。

复现命令（服务器 VAD Python，只读原始数据）：

```bash
cd /home/lab2439/Work/XXL/repo/carla-autodrive-validation/ghost_pedestrian_v9_bg_ablation/audit_ttc_window
/home/lab2439/Work/XXL/envs/vad/vad-b2d-310/bin/python audit_ttc_window.py
```
