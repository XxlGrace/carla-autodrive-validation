# V7 / V8 交接帧 TTC 计分窗口只读离线复核报告

日期：2026-12-27（离线只读复核；未启动或重跑 CARLA，未覆盖任何原始运行数据，未修改冻结实验脚本、V7/V8 原脚本或论文）
复核对象：V7 全部 **940** 次有效运行（45 个配置）、V8 全部 **6080** 次有效运行（300 个模型-坐标配置）。
主审计脚本：`ttc_window_audit_v7_v8/audit_v7_v8_ttc_window.py`
修正后的独立计分脚本：`ttc_window_audit_v7_v8/score_paper_ttc_corrected.py`

## 1. 结论摘要

- **方法**：复用 V9 已验证方法。对每个有效运行读取原始 `summary.json`、`trace.jsonl`、`trace_ext.jsonl`（只读），以 `trace.jsonl` 首个 `phase=interaction` 帧确定交接帧；因 `trace_ext.jsonl` 不含 `frame` 字段，将 `trace_ext.jsonl` 与 `trace.jsonl` 逐行对齐（行数、`t`、`phase` 全部一致）后取同一索引；验证前一帧为 `warmup`、交接帧 `t == round(t_handover_s, 5)` 且交接帧状态完整。
- **交接帧核验**：V7 940/940、V8 6080/6080 均找到交接帧并完整对齐；前一帧全部为 `warmup`（不把初始化帧纳入窗口）；`t_handover` 五位小数匹配、状态完整性均 100%；原 V7/V8 评分结果（最小 TTC、失效标签）均按原值 100% 复现（V7 940/940，V8 6080/6080）。
- **交接帧行人速度与 TTC**：V7 和 V8 的全部有效运行在交接帧均**尚未释放行人**（`handover_released=False`），记录的行人速度分量为 0，实际速度 `0.000000 m/s`（全部 940/940 与 6080/6080；`walker_speed_act` 亦为 0）；因此交接帧的论文几何 TTC 全部为 `+inf`（V7 940/940，V8 6080/6080），没有交接帧 TTC < 1.0 s 的运行。
- **补入交接帧前后**：V7、V8 全部有效运行的最小 TTC **0 条变化**、TTC-only 失效标签 **0 条变化**、V7/V8 原联合失效标签（行人碰撞或 TTC<1.0，沿用原论文判据）**0 条变化**；所有配置的失效次数与 H/L/U 分类 **0 个变化**。因此没有受影响的配置或论文图表，无需定位受影响图件（亦未修改论文）。
- **整体计数**：V7 补入前后均为 **378/940** 失效（TTC-only 与联合失效相同；LEAD 214/480，VAD 164/460）；V8 补入前后均为 **3309/6080** 失效（TTC-only 与联合失效相同；LEAD 1622/3000，VAD 1687/3080）。V7 配置标签分布 H21 / L15 / U9，V8 配置标签分布 H172 / L91 / U37，补入前后完全相同。
- **原因**：原 `night_ttc.reference_ttcs` 使用 `t >= t_handover_full - 1e-9`，而 `trace_ext` 时间是 `round(t,5)`；交接帧总是比 `t_handover_full` 早约 `7.6e-8 s`，故在全部 7020 次运行中被排除，窗口起点统一晚一帧（+0.05 s，少 1 帧）。补入交接帧后窗口起点改为真实交接帧时间、帧数 +1，但交接帧 TTC 全为 `+inf`，所以最小 TTC 位于原有后续帧，所有数值与标签保持不变；观察窗口终点 7020/7020 不变。

## 2. 对齐与接口核验明细

| 核查项 | V7（940） | V8（6080） |
|---|---:|---:|
| 有效运行总数 | 940 | 6080 |
| summary 状态 final | 940/940 | 6080/6080 |
| `trace` 与 `trace_ext` 长度一致 | 940/940 | 6080/6080 |
| `trace_ext` 与 `trace` 逐行 `t`/`phase` 对齐 | 940/940 | 6080/6080 |
| 首个 `interaction` 交接帧存在 | 940/940 | 6080/6080 |
| 交接帧前一行为 `warmup` | 940/940 | 6080/6080 |
| 交接帧 `t == round(t_handover_s,5)` | 940/940 | 6080/6080 |
| 交接帧状态字段完整（TTC 可算） | 940/940 | 6080/6080 |
| 原评分器最小 TTC / 失效标签复现 | 940/940 | 6080/6080 |
| 交接帧被原窗口排除 | 940/940 | 6080/6080 |
| 交接帧被修正窗口纳入 | 940/940 | 6080/6080 |
| 修正后窗口帧数 = 原窗口帧数 + 1 | 940/940 | 6080/6080 |
| 修正前后窗口终点一致 | 940/940 | 6080/6080 |
| 交接帧 `released=False` | 940/940 | 6080/6080 |
| 交接帧行人实际速度 > 0.03 m/s | 0/940 | 0/6080 |
| 交接帧 TTC 为有限值 | 0/940 | 0/6080 |
| 交接帧 TTC < 1.0 s | 0/940 | 0/6080 |

## 3. 补入交接帧前后的结果对比

判据：沿用论文几何（自车有向矩形 half-length 2.4462 m、half-width 0.9184 m，行人外接圆半径 0.2654 m，完整平面状态逐帧计算），严格 `min TTC < 1.0 s` 判 TTC 失效，恰为 1.0 s 不失效；原 V7/V8 联合判据另含行人碰撞（`collision_pedestrian`），但本次所有运行的联合失效与 TTC-only 失效计数相同。分组与 H/L/U 沿用原规则：α=0.20，Wilson 95% 双侧区间，下界 ≥0.20 为 H、上界 <0.20 为 L、否则 U；V7 按 task 配置（45 个，其中 `C_BR_LEAD_01` n=60、其余 n=20），V8 按 model+坐标配置（300 个，其中 298 个 n=20、两个关键 U 追加点 n=60）。

| 版本 | 运行数 | 配置数 | 修正前 TTC 失效 | 修正后 TTC 失效 | 修正前联合失效 | 修正后联合失效 | 最小 TTC 变化 | TTC 标签变化 | 联合标签变化 |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| V7 | 940 | 45 | 378 | 378 | 378 | 378 | 0 | 0 | 0 |
| V8 | 6080 | 300 | 3309 | 3309 | 3309 | 3309 | 0 | 0 | 0 |

配置级失效次数与 H/L/U 分类全部保存在以下文件中，逐配置对比均显示 `delta_k_ttc=0`、`delta_k_joint=0`、`before_label_* == after_label_*`、`label_changed_runs=0`：

- `v7_by_config_before_after.csv`（45 行）
- `v8_by_config_before_after.csv`（300 行）

标签分布汇总：

| 版本/模型 | 运行数 | 配置数 | 修正前 TTC 失效 | 修正后 TTC 失效 | 修正前联合失效 | 修正后联合失效 |
|---|---:|---:|---:|---:|---:|---:|
| V7 LEAD | 480 | 22 | 214 | 214 | 214 | 214 |
| V7 VAD | 460 | 23 | 164 | 164 | 164 | 164 |
| V8 LEAD | 3000 | 150 | 1622 | 1622 | 1622 | 1622 |
| V8 VAD | 3080 | 150 | 1687 | 1687 | 1687 | 1687 |

## 4. 受影响的配置与论文图表

**没有发现任何失效标签或最小 TTC 变化**（`v7_changes.csv`、`v8_changes.csv` 均仅有表头），因此不存在需要定位的受影响配置、V7/V8 论文表格或图件。原 V7/V8 论文图表与结论不受本次时间窗复核影响；本次未修改论文、冻结脚本或原始数据。

## 5. 修正后的独立计分脚本

`ttc_window_audit_v7_v8/score_paper_ttc_corrected.py` 提供独立可复现的正确计分实现：

- 读取单个运行目录（`--run-dir`）或按 ledger 有效行批量重算（`--ledger ... --out ...`）；
- 强制核对 `trace.jsonl` 与 `trace_ext.jsonl` 行数及逐行 `t`/`phase`，以首个 `phase=interaction` 帧确定交接帧，要求前一帧为 `warmup` 且 `t == round(t_handover_s,5)`；
- 计分窗口严格为交接帧索引 `h_idx .. end`（包含交接帧，排除所有预热/初始化帧，观察窗口终点沿用原运行最后一条记录）；
- 保持相同 TTC 求解、几何与严格 `<1.0 s` 判据；默认 `--geometry paper` 使用冻结论文常数（2.4462×0.9184 m、r=0.2654 m），并支持 `--geometry recorded` 以兼容 V9 的逐帧记录 bbox 版本；
- 输出 `handover_frame`、`handover_released`、`handover_walker_speed_mps`、`handover_ttc_s`、`window_start_t`、`window_end_t`、`window_frames`、`minimum_ttc_s`、`minimum_ttc_time_s`、`minimum_ttc_frame`、`failure_ttc`、`failure_joint`、`ttc_quality`。
- 已用一个“交接帧才出现 TTC<1.0 的合成运行”验证：旧一点过滤会漏掉该帧，修正脚本正确把窗口起点设为 5.15 s、将交接帧 TTC=0.19768 s 纳入并将 `failure_ttc=1`；实际 V7/V8 全量审计另验证了 7020/7020 次原结果复现与零变化。

## 6. 交付文件

- `audit_v7_v8_ttc_window.py`：只读全量审计脚本（V7/V8）
- `score_paper_ttc_corrected.py`：修正后的独立计分脚本
- `v7_per_run_ttc_window_audit.csv`：V7 940 行逐运行对照
- `v8_per_run_ttc_window_audit.csv`：V8 6080 行逐运行对照
- `v7_by_config_before_after.csv`、`v8_by_config_before_after.csv`：逐配置失效次数、Wilson 区间、H/L/U 前后对照
- `v7_changes.csv`、`v8_changes.csv`：变化清单（均无变化）
- `v7_audit_summary.json`、`v8_audit_summary.json`、`combined_audit_summary.json`：核验计数、交接帧速度/TTC统计
- `AUDIT_V7_V8_TTC_WINDOW_REPORT.md`：本报告

复现命令（服务器 VAD Python，读取现有 `/home/lab2439/Work/XXL/v7_runs/runs` 与 `v8_runs/runs`，只读）：

```bash
cd /home/lab2439/Work/XXL/repo/carla-autodrive-validation/ttc_window_audit_v7_v8
/home/lab2439/Work/XXL/envs/vad/vad-b2d-310/bin/python audit_v7_v8_ttc_window.py

# 修正后的独立单运行/批量计分示例
/home/lab2439/Work/XXL/envs/vad/vad-b2d-310/bin/python score_paper_ttc_corrected.py \
  --run-dir /home/lab2439/Work/XXL/v7_runs/runs/lead/v7_B1_LEAD_01_r00_s160000
/home/lab2439/Work/XXL/envs/vad/vad-b2d-310/bin/python score_paper_ttc_corrected.py \
  --ledger /home/lab2439/Work/XXL/repo/carla-autodrive-validation/ghost_pedestrian_v8/results/run_ledger_v8.csv \
  --out /tmp/v8_corrected_ttc.csv
```
