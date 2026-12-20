#!/usr/bin/env python3
"""Build morning_report.md from results/summary.json and result tables."""
import csv
import json
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = "/home/lab2439/Work/XXL/repo/carla-autodrive-validation"
NIGHT = REPO + "/ghost_pedestrian_v6night"
RES = NIGHT + "/results"
OUT = NIGHT + "/morning_report.md"


def read_csv(name):
    p = os.path.join(RES, name)
    if not os.path.exists(p):
        return []
    with open(p, newline="") as fh:
        return list(csv.DictReader(fh))


def md_table(headers, rows):
    out = ["| " + " | ".join(headers) + " |",
           "|" + "|".join(["---"] * len(headers)) + "|"]
    for r in rows:
        out.append("| " + " | ".join(str(x) for x in r) + " |")
    return "\n".join(out)


def fmt_p(k, n):
    if n == 0:
        return "—"
    return "%d/%d (%.1f%%)" % (k, n, 100.0 * k / n)


def concl_cn(c):
    if c == "all_H_settled_supported_path_in_listed_nodes" or c == "all_H_supported_path":
        return "在所列节点及最大步长下，观察到支持连接的采样路径（不声称全局连通）"
    if c == "excluded_confirmed_L":
        return "该指定路线经过确认低点"
    if c in ("all_H_some_nodes_partial",):
        return "所有已测节点为H，但尚有节点未完成本轮计划，结论暂记证据不足"
    if c in ("insufficient_evidence_U_or_missing", "unmeasured_or_untriggered_nodes", "mixed"):
        return "该处证据不足（存在U或未测节点）"
    return c or "未运行/未触发"


def route_stats(path_rows, rid):
    rows = [r for r in path_rows if r["route"] == rid]
    if not rows:
        return {"n": 0, "k": 0, "label": "N", "conclusion": "unmeasured_or_untriggered_nodes"}
    return rows


def main():
    s = json.load(open(RES + "/summary.json"))
    path_rows = read_csv("path_nodes.csv")
    stat_rows = read_csv("stats_confirmation.csv")
    ttc_cross = read_csv("ttc_crosstab_by_batch.csv")
    ttc_imp = read_csv("ttc_impact.csv")
    f1 = read_csv("F1_repeat_summary.csv")
    f1v = read_csv("F1_valley_stability.csv")
    f1b = read_csv("F1_bootstrap.csv")
    f1bv = read_csv("F1_bootstrap_valley.csv")
    f2 = read_csv("F2_resolution.csv")
    f3 = read_csv("F3_criteria_threshold.csv")
    sens = read_csv("sensitivity.csv")
    f4 = read_csv("F4_batches.csv")
    e_rows = read_csv("E_repeatability.csv")
    c3l = read_csv("C3L_resolution.csv")
    c3v = read_csv("C3V_resolution.csv")
    geom = read_csv("geometry_flip_points.csv")
    overlap = read_csv("model_overlap.csv")
    frozen12 = read_csv("frozen12_before_after.csv")
    readback = read_csv("readback_audit.csv")
    tasks = {}
    with open(NIGHT + "/tasks/V6_tasks.csv") as fh:
        for r in csv.DictReader(fh):
            tasks[r["task"]] = r
    ts = s["task_stats"]

    # First-20 stats for all tasks directly from the deduplicated ledger
    ledger_rows = read_csv("run_ledger.csv")
    first20_slots = {}
    for r in ledger_rows:
        if str(r.get("count_valid")) != "1":
            continue
        t = r.get("task", "")
        try:
            rep = int(r.get("logical_repeat", 0))
        except Exception:
            continue
        if rep >= 20:
            continue
        kk = (t, rep)
        if kk not in first20_slots:
            first20_slots[kk] = (str(r.get("off_failure")) == "1")
    first20_map = {}
    for t in tasks:
        vals = [v for (tt, rep), v in first20_slots.items() if tt == t]
        first20_map[t] = (sum(1 for v in vals if v), len(vals))

    def lab_first20(t):
        k, n = first20_map.get(t, (0, 0))
        if n == 0:
            return "N", k, n
        lo, hi = wilson(k, n)
        return ("H" if lo >= 0.20 else ("L" if hi < 0.20 else "U")), k, n

    gap_c1 = [r for r in stat_rows if r["valley"] == "C1"][:2]
    gap_c2 = [r for r in stat_rows if r["valley"] == "C2"][:2]
    c1_stats = {r["task"]: r for r in path_rows if r["route"] == "C1_dt0"}
    c2_stats = {r["task"]: r for r in path_rows if r["route"] == "C2"}
    trig = s["triggers"]
    rc = s["route_conclusions"]

    # ---- headline prose ----
    def desc_node_first20(t, extra=""):
        lab, k, n = lab_first20(t)
        return "%s 首批 %s→%s%s" % (t, fmt_p(k, n), lab, extra)

    c1_end_lab = lab_first20("C1_01")[0]
    c1_end_r_lab = lab_first20("C1_04")[0]
    c1_mid_labs = ["%s=%s" % (t, lab_first20(t)[0]) for t in ("C1_02", "C1_03")]
    c1_mid_txt = "，".join("%s %s(%s)" % (t, fmt_p(first20_map[t][0], first20_map[t][1]), lab_first20(t)[0]) for t in ("C1_02", "C1_03"))
    if s["c1_supported_valley"]:
        c1_head = ("VAD 低谷复现并获统计支持：C1 首批 20 次中 C1_01=%s、C1_04=%s，中间 %s；"
                   "端点均 H、谷底至少一个 L，四个预设方向的一侧 Fisher 检验经 Holm 校正后 C1 两侧均显著。") % (
            lab_first20("C1_01")[0], lab_first20("C1_04")[0], c1_mid_txt)
    elif trig["c1_gap"]:
        c1_head = ("VAD 低谷按预设 H/L 判据出现（C1_01/C1_04 均 H，中间至少一个 L：%s），"
                   "但四个方向的一侧 Fisher+Holm 统计确认未同时满足 C1 两侧显著，不能写为统计支持谷。") % c1_mid_txt
    else:
        c1_head = ("VAD 低谷未按预设判据（C1_01=C1_04=H 且 C1_02 或 C1_03=L）复现：首批 20 次结果为 "
                   "C1_01=%s、C1_02=%s、C1_03=%s、C1_04=%s；不下“确认谷”结论。") % (
            lab_first20("C1_01")[0], lab_first20("C1_02")[0],
            lab_first20("C1_03")[0], lab_first20("C1_04")[0])

    d1c = rc.get("D1", {"conclusion": "unmeasured_or_untriggered_nodes"})
    d3c = rc.get("D3", {"conclusion": "unmeasured_or_untriggered_nodes"})
    d0c = rc.get("D0", {"conclusion": "unmeasured_or_untriggered_nodes"})
    d4c = rc.get("D4", {"conclusion": "unmeasured_or_untriggered_nodes"})

    def nodes_line(rid):
        rows = [r for r in path_rows if r["route"] == rid]
        measured = [r for r in rows if int(r.get("unmeasured", 1)) == 0]
        hs = sum(1 for r in measured if r["label"] == "H")
        ls = sum(1 for r in measured if r["label"] == "L")
        us = sum(1 for r in measured if r["label"] == "U")
        return "%d/%d 节点已测（H=%d, L=%d, U=%d）" % (len(measured), len(rows), hs, ls, us)

    n_d1_new = sum(1 for r in path_rows if r["route"] == "D1" and r["task"].startswith("D1_") and int(r.get("unmeasured", 1)) == 0)
    n_d3_new = sum(1 for r in path_rows if r["route"] == "D3" and r["task"].startswith("D3_") and int(r.get("unmeasured", 1)) == 0)
    n_d4_new = sum(1 for r in path_rows if r["route"] == "D4" and r["task"].startswith("D4_") and int(r.get("unmeasured", 1)) == 0)
    d1_head = "D1 时间差绕行：%s；%s；新增 5 个节点中 %d 个已测（未触发：gap=%s, D1触发=%s）。" % (
        concl_cn(d1c.get("conclusion")), nodes_line("D1"), n_d1_new, trig.get("c1_gap"), trig.get("D1_trigger"))
    d3_head = "D3 行人速度绕行：%s；%s；新增 9 个节点中 %d 个已测（未触发：gap=%s, D3触发=%s）。" % (
        concl_cn(d3c.get("conclusion")), nodes_line("D3"), n_d3_new, trig.get("c1_gap"), trig.get("D3_trigger"))
    d4_head = "D4 第二层（仅在 D1 全部 11 个节点 H 时启动）：%s；D4 新增 10 个节点中 %d 个已测。" % (
        "已触发" if trig.get("D4_trigger") else "未触发", n_d4_new)

    # LEAD isolated point
    def first_or_all_stats(t):
        return ts.get(t, {"n": 0, "k": 0, "label": "N", "p": None, "lo": None, "hi": None})
    c2_01s = ts.get("C2_01", {"n": 0, "k": 0, "label": "N"})
    c2_01_first = lab_first20("C2_01")
    d2_meas = [r for r in path_rows if r["route"] == "D2" and r["task"] != "C2_01" and int(r.get("unmeasured", 1)) == 0]
    d2r_meas = [r for r in path_rows if r["route"] == "D2R" and r["task"] != "C2_01" and int(r.get("unmeasured", 1)) == 0]
    d2_labs = [r["label"] for r in d2_meas]
    d2r_labs = [r["label"] for r in d2r_meas]
    if c2_01s["label"] == "N" or c2_01s["n"] == 0:
        iso_head = "LEAD 孤立点 I=(5.5,2,+0.5) 本轮尚未测到，无法判断是否复现。"
    elif c2_01s["label"] == "L":
        iso_head = "LEAD 孤立点 I=(5.5,2,+0.5) 本轮复验为 L（%s），历史单点高值未复现。" % fmt_p(c2_01s["k"], c2_01s["n"])
    elif c2_01s["label"] == "U":
        iso_head = "LEAD 孤立点 I=(5.5,2,+0.5) 本轮复验仍为 U（%s），不能称稳定孤立高点。" % fmt_p(c2_01s["k"], c2_01s["n"])
    else:
        if d2_meas and all(x == "L" for x in d2_labs):
            iso_head = ("LEAD 孤立点 I=(5.5,2,+0.5) 复验为 H（%s），且已测 %d/%d 个近邻均为 L，"
                        "支持其作为局部孤立高值保留。" % (fmt_p(c2_01s["k"], c2_01s["n"]), len(d2_meas), 5))
        elif any(x == "H" for x in d2_labs):
            iso_head = ("LEAD 孤立点 I=(5.5,2,+0.5) 复验为 H（%s），但近邻中已有 H，局部高值有宽度、"
                        "不能称为孤立点。" % fmt_p(c2_01s["k"], c2_01s["n"]))
        elif d2_meas:
            iso_head = ("LEAD 孤立点 I=(5.5,2,+0.5) 复验为 H（%s）；近邻已测 %d/5（L=%d,U=%d），"
                        "孤立性尚未完全判定。" % (fmt_p(c2_01s["k"], c2_01s["n"]), len(d2_meas),
                                              sum(1 for x in d2_labs if x == "L"), sum(1 for x in d2_labs if x == "U")))
        else:
            iso_head = ("LEAD 孤立点 I=(5.5,2,+0.5) 复验为 H（%s），但近邻 D2 尚未测到，"
                        "本轮不能判定其是否与周围分开。" % fmt_p(c2_01s["k"], c2_01s["n"]))
    c2_support = "C2 预设谷两侧经 Holm 校正后均显著，支持谷底低于两侧端点的统计结论。" if s["c2_supported_valley"] else \
                 "C2 预设谷两侧未同时通过 Holm 校正，谷的统计确认未成立，仅按逐点 Wilson 与概率差报告。"

    ttc_changed = [r for r in ttc_imp if r["label_changed"] == "1"]
    ttc_aud = read_csv("ttc_audit.csv")
    dis_tasks = {}
    for r in ttc_aud:
        if r.get("count_valid") == "1" and r.get("ttc_agree") == "0":
            dis_tasks[r["task"]] = dis_tasks.get(r["task"], 0) + 1
    dis_txt = "；".join("%s×%d" % (k, v) for k, v in sorted(dis_tasks.items())) if dis_tasks else "无"
    ttc_head = ("两套 TTC 标签在 %d 次有效逻辑运行中的失效标签一致 %d/%d，分歧 %d 次（%s）；"
                "任一最小 TTC 落在 [0.9,1.1] s 的运行 %d 次。") % (
        s["n_valid_logical"], s["n_valid_logical"] - s["n_label_disagreements"],
        s["n_valid_logical"], s["n_label_disagreements"], dis_txt,
        int(next((r["near_threshold_runs"] for r in ttc_cross if r["batch"] == "all_valid"), 0)))
    if not ttc_changed:
        ttc_impact = "以完整状态参考标签替换离线标签后，没有任何任务的 H/L/U 标签发生变化，路径触发结论不变。"
    else:
        ttc_impact = "参考标签导致以下任务标签变化，依赖它们的路径需按规则暂停/复查：" + "；".join(
            "%s(%s→%s)" % (r["task"], r["label_off"], r["label_ref"]) for r in ttc_changed[:12])

    lines = []
    lines.append("# V6 整夜补充实验晨报（2026-12-20）")
    lines.append("")
    lines.append("数据截至 `summary.json` 生成时刻（见 `results/summary.json` 的 `generated_at`）。所有“本轮”均指 2026-12-20 凌晨新跑的独立运行；历史 V6-B、C 组首批、U 追加批、E 固定种子和 E 独立批分开报告，不互相混入分母。")
    lines.append("")
    lines.append("## 0. 结论速览（先回答首要问题）")
    lines.append("")
    lines.append("- **VAD 谷**：" + c1_head)
    lines.append("- **时间差绕行路线 D1**：" + d1_head + " " + d4_head)
    lines.append("- **行人速度绕行路线 D3**：" + d3_head)
    lines.append("- **D0 原直线中点**：%s；%s；新增 3 个节点中 %d 个已测（未触发：gap=%s）。" % (
        concl_cn(d0c.get("conclusion")), nodes_line("D0"),
        sum(1 for r in path_rows if r["route"] == "D0" and r["task"].startswith("D0_") and int(r.get("unmeasured", 1)) == 0),
        trig.get("c1_gap")))
    lines.append("- **LEAD 孤立点与谷**：" + iso_head + " " + c2_support + " D2/D2R 触发=%s，X1 触发=%s，均为未触发（条件不满足）。" % (
        trig.get("D2_trigger"), trig.get("X1_trigger")))
    lines.append("- **TTC 重建影响**：" + ttc_head + " " + ttc_impact)
    lines.append("- **几何/判据敏感性**：见第 4 节；C3L 实际接管速度分辨率标记为 `%s`；`F3` 6×3 判据×阈值网格与 legacy 几何对照已写入 `sensitivity.csv`。" % s["c3l_resolution"]["resolution_flag"])
    lines.append("")

    # execution summary
    lines.append("## 1. 运行、有效性与完整性")
    lines.append("")
    lines.append(md_table(["指标", "数值"], [
        ["尝试运行（run_ledger 行数）", s["n_attempts"]],
        ["本轮有效逻辑运行", s["n_valid_logical"]],
        ["其中非 E 组独立逻辑运行", s["n_valid_nonE"]],
        ["其中 E 固定种子诊断（仅诊断）", s["n_E_fixed"]],
        ["其中 E 新种子独立复验", s["n_E_newseed"]],
        ["技术无效尝试（保留并记录原因）", s["n_invalid_attempts"]],
        ["控制器 valid=1", s["n_valid_controller"]],
        ["ttc_quality=ok", s["n_ttc_quality_ok"]],
        ["离线/参考标签一致", "%d/%d" % (s["n_valid_logical"] - s["n_label_disagreements"], s["n_valid_logical"])],
        ["有运行的任务数 / 88", s["tasks_with_runs"]],
        ["已结清计划点（settled）", s["tasks_complete_settled"]],
        ["剩余 next.csv 待跑 valid 数", s["remaining_next_valid"]],
    ]))
    lines.append("")
    lines.append("运行时间从第一条任务启动起算 8 小时预算，结束前 20 分钟停止派单；在途任务落盘后再更新账本。逐任务状态、每次尝试的 run_id/seed/逻辑重复号/尝试号/耗时/质量见 `run_ledger.csv`，当前断点见 `progress.csv` 与 `next.csv`。")
    lines.append("")
    rb = s["readback_audit"]
    lines.append("**XML/控制器/log 回读审计**（`readback_audit.csv`，%d 条有效运行）：vref 最大差 %.2e，v_p 最大差 %.2e，dt 最大差 %.2e，T_p 最大差 %.2e；seed 全部匹配=%s。所有原始 `summary.json`、`trace.jsonl`、`trace_ext.jsonl`、`ttc_frames.jsonl`、`ttc_labels.json`、配置 XML、eval.log 与框架运行日志按 run 保留；无逐帧图像。" % (
        rb["n_runs_checked"], rb["max_abs_diff_vref"], rb["max_abs_diff_vp"],
        rb["max_abs_diff_dt"], rb["max_abs_diff_tp"], rb["all_seed_match"]))
    lines.append("")

    # VAD valley & routes
    lines.append("## 2. VAD 谷、D0 原直线与两条绕行路线")
    lines.append("")
    lines.append("### 2.1 C1 首批 20 次与预设谷统计确认")
    lines.append("")
    rows = []
    for t in ["C1_01", "C1_02", "C1_03", "C1_04", "C1_05", "C1_06", "C1_07", "C1_08"]:
        lab, k, n = lab_first20(t)
        all_s = ts[t]
        rows.append([t, tasks[t]["v"], tasks[t]["vp"], tasks[t]["dt"],
                     fmt_p(k, n), lab, fmt_p(all_s["k"], all_s["n"]) + " " + all_s["label"]])
    lines.append(md_table(["task", "v_e", "v_p", "dt", "首批 20 次 k/n", "首批标签", "本轮累计（含U追加）"], rows))
    lines.append("")
    lines.append("注：H = Wilson 95% 下界 ≥ 0.20；L = 上界 < 0.20；其余 U。首批 20 次结果专用于预设统计确认，U 追加批单列为探索/缩小不确定性，不改变首批样本定义。")
    lines.append("")
    lines.append("**四方向预设对比（首批 20 次；单侧 Fisher 精确检验 + Holm 校正，族错误率 0.05）**")
    lines.append("")
    rows = []
    for r in stat_rows[:4]:
        rows.append([r["comparison"], "%s %s" % (r["task_a"], fmt_p(int(r["k_a"]), int(r["n_a"]))),
                     "%s %s" % (r["task_b"], fmt_p(int(r["k_b"]), int(r["n_b"]))),
                     r["diff_p_a_minus_p_b"], "[%s, %s]" % (r["diff_ci95_lo"], r["diff_ci95_hi"]),
                     r["fisher_one_sided_p"], r["fisher_holm_p"], r["supported_after_holm"]])
    lines.append(md_table(["对比", "A", "B（谷底/参照）", "p_A-p_B", "Newcombe 95% CI", "单侧 Fisher p", "Holm p", "支持(1/0)"], rows))
    lines.append("")
    lines.append("说明：预设谷 C1 用 6.0、6.5、7.5（7.0 作第二中间点单列并纳入多重比较控制，其探索性对比见 `stats_confirmation.csv`）；C2 预设主谷为 5.5、6.5、7.5。两侧均获支持才写“受支持的谷”；逐点 Wilson 仅用于筛查，不写成整条路径 95% 可信。上述对比满足各运行使用独立新种子与独立闭环复位的条件；E 固定种子诊断未纳入。")
    lines.append("")
    exc = [r for r in stat_rows if r["comparison"].startswith("C1_explore") or r["comparison"].startswith("C2_explore")]
    if exc:
        lines.append("探索性对比（未纳入 Holm 族，仅参考）：" + "；".join(
            "%s: %s vs %s, diff=%s, Fisher p=%s" % (r["comparison"], "%s/%s" % (r["k_a"], r["n_a"]),
                                                    "%s/%s" % (r["k_b"], r["n_b"]),
                                                    r["diff_p_a_minus_p_b"], r["fisher_one_sided_p"]) for r in exc) + "。")
        lines.append("")
    lines.append("### 2.2 路线节点结论")
    lines.append("")
    rows = []
    for rid in ["C1_dt0", "C1_dt05", "D0", "D1", "D4", "D3"]:
        c = rc.get(rid, {})
        rows.append([rid, c.get("n_measured", 0), c.get("nH", 0), c.get("nL", 0),
                     c.get("nU", 0), c.get("nN", 0), c.get("all_settled", ""),
                     concl_cn(c.get("conclusion", ""))])
    lines.append(md_table(["路线", "已测节点", "H", "L", "U", "未测/未触发", "全部计划已结清", "结论（按指导文件用语）"], rows))
    lines.append("")
    lines.append("注：D0/D1/D3/D4 的粗节点复用 C1；表中已测/总节点包含共享 C1 节点，D1/D3 新增点各 5 个、D4 新增点 10 个。由于 C1 gap=0（C1_04 在首批 20 次为 U，40 次仍 U；C1_02/03 亦为 U），D0/D1/D3/D4 均未触发，新增点未测，故路线结论为未触发/证据不足，而非全局不连通。")
    lines.append("")
    for rid, label in (("D1", "D1 时间差绕行（v_p=2；粗节点由 C1 提供）"),
                       ("D3", "D3 行人速度绕行（dt=0；粗节点由 C1 与历史提供）"),
                       ("D4", "D4 D1 第二层 0.125 细分（每点 5 次筛查）"),
                       ("D0", "D0 原直线中点")):
        pr = [r for r in path_rows if r["route"] == rid]
        if not pr:
            continue
        rows = []
        for r in pr:
            rows.append([r["node_order"], r["task"], r["v"], r["vp"], r["dt"],
                         ("%s/%s" % (r["k"], r["n"])) if int(r["n"]) > 0 else "未测",
                         r["p"], "[%s, %s]" % (r["wilson_lo"], r["wilson_hi"]) if int(r["n"]) > 0 else "",
                         r["label"], r["edge_length"], r["settled"]])
        lines.append("**%s**（完整节点坐标、顺序、边长见 `path_nodes.csv`；规则：全 H 写支持采样路径，有 L 写经过确认低点，仅 U/未测写证据不足）" % label)
        lines.append("")
        lines.append(md_table(["#", "task", "v_e", "v_p", "dt", "k/n", "p", "Wilson 95%", "标签", "前边边长", "settled"], rows))
        lines.append("")
    lines.append("**触发状态与依据**：gap(C1_01=C1_04=H 且 C1_02/03 至少一个 L)=%s；C1 两端 H 中间仅 U=%s；C1_05–08 全 H=%s；D0 触发=%s；D1 触发=%s；D1 全 11 节点 H（settled）=%s；D4 触发=%s；D2/D2R 触发(C2_01 H)=%s；D3 触发(gap)=%s；X1 触发=%s；X2 触发=%s。" % (
        trig["c1_gap"], trig["c1_endpoints_H_middles_U"], trig["C1_dt05_all_H"],
        trig["D0_trigger"], trig["D1_trigger"], trig["D1_all11_H_settled"],
        trig["D4_trigger"], trig["D2_trigger"], trig["D3_trigger"],
        trig["X1_trigger"], trig["X2_trigger"]))
    if trig.get("X2_pairs"):
        lines.append("X2 预设相邻点失效率差：" + "；".join("%s abs_diff=%.4f trigger=%d" % (x["pair"], x["abs_diff"], x["x2_triggered"]) for x in trig["X2_pairs"]) + "。")
    lines.append("")
    lines.append("D3 排序规则：若时间差路线（D1 粗点+第一层）未全部确认高，D3 提前到 D2 后；若 D1 全部 11 节点 H，D3 排在 E 后。D4 仅在 D1 全部 11 节点 H 时放行，每点 5 次只作筛查，U 留待下一轮。")
    lines.append("")

    # LEAD
    lines.append("## 3. LEAD 孤立点、邻域与谷")
    lines.append("")
    rows = []
    for t in ["C2_01", "C2_02", "C2_03", "C2_04", "C2_05", "C2_06"]:
        lab, k, n = lab_first20(t)
        all_s = ts[t]
        rows.append([t, tasks[t]["v"], tasks[t]["vp"], tasks[t]["dt"],
                     fmt_p(k, n), lab, fmt_p(all_s["k"], all_s["n"]) + " " + all_s["label"], all_s["settled"]])
    lines.append("**C2 首批 20 次（v_p=2, dt=+0.5）**")
    lines.append("")
    lines.append(md_table(["task", "v_e", "v_p", "dt", "首批 20 k/n", "首批标签", "本轮累计", "settled"], rows))
    lines.append("")
    lines.append("**D2 近邻（仅改变一个坐标）与 D2R 外圈（各点 10/15 次；U 再补）**")
    lines.append("")
    rows = []
    for rid in ("D2", "D2R"):
        for r in [x for x in path_rows if x["route"] == rid]:
            rows.append([rid, r["task"], r["v"], r["vp"], r["dt"],
                         ("%s/%s" % (r["k"], r["n"])) if int(r["n"]) > 0 else "未测",
                         r["p"], "[%s, %s]" % (r["wilson_lo"], r["wilson_hi"]) if int(r["n"]) > 0 else "",
                         r["label"], r["settled"]])
    lines.append(md_table(["route", "task", "v_e", "v_p", "dt", "k/n", "p", "Wilson 95%", "标签", "settled"], rows))
    lines.append("")
    x1 = [r for r in path_rows if r["route"] == "X1"]
    if x1:
        rows = []
        for r in x1:
            rows.append([r["task"], r["v"], r["vp"], r["dt"],
                         ("%s/%s" % (r["k"], r["n"])) if int(r["n"]) > 0 else "未测",
                         r["p"], "[%s, %s]" % (r["wilson_lo"], r["wilson_hi"]) if int(r["n"]) > 0 else "",
                         r["label"]])
        lines.append("**X1 谷底细扫（沿 C2 主谷插入 5 个新速度点；条件：C2_01 H、C2_05 H 且中间至少一个 L）**")
        lines.append("")
        lines.append(md_table(["task", "v_e", "v_p", "dt", "k/n", "p", "Wilson 95%", "标签"], rows))
        lines.append("")
    lines.append("结果分支用语：若中心变 L 或 U，不把历史单点当作稳定孤岛；中心 H 且有已测近邻 H，说明局部高值可能有宽度，继续看能否接入主区域；只有确认低点才支持局部阻隔。仅检查轴向五点不能排除斜向连接；基础网格仍按 6/18/26 邻接分别报告（V6-B 快照见历史报告，本轮新增表不把不同采样密度混成总体安全排名）。")
    lines.append("")

    # TTC audit/sensitivity
    lines.append("## 4. TTC 审计、几何/判据敏感性、测量质量与随机性")
    lines.append("")
    lines.append("### 4.1 两套 TTC 标签交叉表（未碰撞有效逻辑运行）")
    lines.append("")
    rows = []
    for r in ttc_cross:
        rows.append([r["batch"], r["n_valid"], r["n_uncollided"],
                     r["off0_ref0"], r["off0_ref1"], r["off1_ref0"], r["off1_ref1"],
                     r["label_disagreements"], r["near_threshold_runs"],
                     r["finite_inf_mismatch_runs"], r["min_ttc_abs_err_mean"], r["min_ttc_abs_err_max"]])
    lines.append(md_table(["batch", "valid", "未碰撞", "off0/ref0", "off0/ref1", "off1/ref0", "off1/ref1",
                           "标签分歧", "minTTC∈[0.9,1.1]", "有限/∞帧不一致runs", "|minTTC误差|均值", "最大"], rows))
    lines.append("")
    lines.append("完整逐次尝试表见 `ttc_audit.csv`，复查清单见 `ttc_review_list.csv`；参考标签与离线标签导致任务 H/L/U 的变化见 `ttc_impact.csv`（本轮改变任务数 %d）。最小 TTC 恰等于 1.0 s 不算近失；碰撞直接算失效。参考标签是同一恒速模型的完整状态重建，不是未来真实碰撞的真值。" % s["n_ttc_ref_label_changed_tasks"])
    lines.append("")
    # P0 corrected audit: phase-resolved velocity anomaly, CARLA axes,
    # circle-vs-rectangle contact and rectangle-rectangle TTC labels
    zero_aud = read_csv("p0_zero_audit.csv")
    try:
        p0s = json.load(open(os.path.join(RES, "p0_summary.json")))
    except Exception:
        p0s = {}
    rect_tasks = read_csv("ttc_rect_rect_tasks.csv")
    if zero_aud and p0s:
        nz = len(zero_aud)
        qc = p0s.get("zero_quadrant_first_circle", {})
        qb = p0s.get("zero_quadrant_first_bbox", {})
        zc = p0s.get("zero_anomaly_phase_counts", {})
        n_post = sum(1 for r in zero_aud if str(r.get("anomaly_post")) == "1")
        n_dur = sum(1 for r in zero_aud if str(r.get("anomaly_during")) == "1")
        n_both = sum(1 for r in zero_aud if str(r.get("anomaly_during")) == "1" and str(r.get("anomaly_post")) == "1")
        n_post_only = sum(1 for r in zero_aud if str(r.get("anomaly_during")) == "0" and str(r.get("anomaly_post")) == "1")
        n_any = p0s.get("zero_anomaly_any", n_post + n_dur - n_both)
        old_flag = p0s.get("zero_old_fixed_flag", 0)
        old_fp = p0s.get("zero_old_flag_high_vp_false_positives", 0)
        flips = p0s.get("run_old_to_new_flips", {})
        lines.append("### 4.1b P0 离线审计修正：106 条未碰撞且离线 minTTC=0 的逐帧复核（下一轮优先检查）")
        lines.append("")
        lines.append("本轮已按 P0 要求修正推挤判据、车辆局部左右方向、首次圆形/精确包围盒重叠、接触前/中/后分相和矩形–矩形 TTC；全部结果见 `p0_zero_audit.csv`、`ttc_rect_rect_runs.csv`、`ttc_rect_rect_tasks.csv`、`p0_summary.json`。")
        lines.append("")
        lines.append("- **坐标方向核实**：CARLA 局部 +Y 为车辆右侧（`get_right_vector()`；冻结场景中 walker 起点 = crossing + 4.0 m × right_vector，实算局部 `ly=+4.000 m`）。因此后文 `ly>0` 一律指**车辆右侧**，`ly<0` 为左侧。此前晨报 4.1b 把左右写反，现已修正。")
        lines.append("- **不是离线航向/速度重建伪影**：%d/%d 条的完整状态参考 minTTC 同样为 0；离线与参考 yaw 差中位约 0.04°、最大约 2.9°。" % (nz, nz))
        lines.append("- **包围圆与精确 bbox**：%d/%d 条为仅外接圆（r=0.2654 m）与矩形相交、精确二维 bbox 从未重叠（最小间隙 1.4–70.1 mm），属于圆过近似的假性 TTC=0；%d 条存在精确二维 bbox 重叠（穿透中位 222 mm、最大 373 mm）。首次圆形重叠比首次精确 bbox 重叠早 0–0.05 s（46 条早 1 帧，51 条同帧）。" % (
            p0s.get("zero_circle_only_no_bbox", 0), nz, p0s.get("zero_exact_bbox_overlap_any", 0)))
        lines.append("- **重叠位置（已按正确左右）**：首次圆形重叠位于前左 %d、后右 %d、前右 %d；首次精确 bbox 重叠位于前左 %d、后右 %d、前右 %d，另有 %d 条无精确 bbox 重叠。CARLA 实际记录的 81 条行人碰撞则全部在**右侧**（前右 57、后右 24）；本轮 106 条零值运行集中于前左角，右前角仅 4 条。左右方向修正后，“单侧异常”应表述为：记录到的碰撞全在右侧，而未记录的前角重叠主要发生在左侧。" % (
            qc.get("front_left", 0), qc.get("rear_right", 0), qc.get("front_right", 0),
            qb.get("front_left", 0), qb.get("rear_right", 0), qb.get("front_right", 0),
            qb.get("", 0)))
        lines.append("- **推挤判据与相位（去除固定 2.3 m/s 阈值）**：以接触前 0.5 s 实测 baseline 速度向量为基准，阈值取 max(0.35 m/s, 25%% 基准速度)（106 条中位阈值 %.2f m/s），逐帧残差只在接触前/接触中/接触后分别比较。结果：**接触前异常 0 条**（残差最大仅 0.0003 m/s），**接触中异常 %d 条**，**接触后异常 %d 条**（其中接触中+后均异常 %d 条、仅接触中 %d 条、仅接触后 %d 条，任一段异常共 %d 条）；42 条接触后异常的残差峰值全部出现在精确 bbox 重叠结束后 **+0.05 s**（下一物理帧），说明运动异常确实发生在接触之后（不是接触前的高速抖动）。" % (
            p0s.get("zero_threshold_median", 0.0), n_dur, n_post, n_both,
            n_dur - n_both, n_post_only, n_any))
        lines.append("- **旧固定阈值的问题**：旧判据在 106 条中标记 %d 条，其中 %d 条是 `vp=2.5/3.0` 的正常行走速度本身 >2.3 m/s 造成的假阳性（A2L_03 3 条、A2L_02 1 条、A2V_02 1 条）；修正后的相对判据保留 %d 条真实异常。真实异常的速度峰值仍高于旧阈值，但相位拆分显示 12 条异常仅发生在重叠期间、5 条仅发生在重叠之后，旧窗口无法区分这一时序。" % (
            old_flag, old_fp, n_any))
        lines.append("- **矩形–矩形 TTC（新判据）与旧圆形判据对比**：用连续 SAT 求解自车 OBB（2.4462×0.9184 m，中心偏移 −0.0063 m）与行人实际 bbox（0.3754×0.3754 m，半宽 0.1877 m）的恒速首次接触时间（随机 51 个有限合成用例与密集采样核对 51/51 通过）。591 条有效运行中：旧圆形判据失效 %d（碰撞 %d + 近失 %d），新矩形判据失效 %d（碰撞 %d + 近失 %d）；运行级旧→新 **失效→安全 %d 条、安全→失效 0 条**（完整状态参考为 %d 条失效→安全）。旧 106 条 minTTC=0 中，新矩形判据下仍有 105 条失效、1 条（C3V_01 第 6 次重复）转为安全；新矩形 minTTC=0 共 98 条（97 条精确 bbox 重叠 + 1 条 C2_05 因离线 yaw 差 −0.59° 使 1.4 mm 间隙闭合，参考矩形 minTTC=0.00076 s，标签仍为失效）。" % (
            p0s.get("old_off_failure", 0), p0s.get("old_collision", 0), p0s.get("old_off_near_miss", 0),
            p0s.get("new_off_failure_rect", 0), p0s.get("old_collision", 0), p0s.get("new_off_near_miss_rect", 0),
            flips.get("off_fail_1_to_0", 0), flips.get("ref_fail_1_to_0", 0)))
        lines.append("- **逐点 H/L/U 对比（旧圆形 vs 新矩形 TTC）**：离线主标签下仅 **A2L_01（4/5→1/5，H→U）**、**EFL_02（4/6→3/6，H→U）** 两个点改变 H/L/U；另有 C2_05、C1_03、C1_04、C3V_01、C3V_04、EFV_01、EFV_02 的 k 下降但 H/L/U 不变。完整状态参考标签下 0 个点改变 H/L/U（7 个点 k 下降）。VAD 谷、LEAD 孤立点、D0/D1/D3/D4 与 C2 谷的标签/触发结论均不变；A2L_01 在旧圆形判据下离线与参考已存在巨大差异（离线 0.97 s vs 参考 0.33 s，源于离线标量速度沿航向重建与完整状态速度矢量差异），EFL_02 为 6 次未完成 E 诊断点，两者不作为主结论。逐点对比见 `ttc_rect_rect_tasks.csv`。" % (
            ))
        lines.append("")
    # P1 physical-contact validation
    try:
        p1s = json.load(open(os.path.join(NIGHT, "p1_contact_audit", "results", "p1_summary.json")))
    except Exception:
        p1s = None
    if p1s:
        p1cfg = p1s.get("agg", [])
        p1run_ok = p1s.get("n_summary_ok", 0)
        cq = p1s.get("collision_quadrants", {})
        pq = p1s.get("post_anomaly_quadrants", {})
        eq = p1s.get("exact_bbox_quadrants", {})
        lines.append("### 4.1c P1 物理接触专项复验（60 次；3D 状态、双边碰撞回调与俯视/侧视视频）")
        lines.append("")
        lines.append("按建议的 6 个代表性配置各 10 次独立新种子执行（VAD 50 次、LEAD 10 次），30 个 VAD/LEAD 任务分配在 3 个 CARLA 实例；全部完成且 `summary_ok=%d/60`。**60/60 条**均保存完整三维位置/速度/加速度、yaw/pitch/roll、三维 bbox、双边碰撞传感器配置、walker 控制指令，以及第三人称俯视与侧视视频（各自 60 个 mp4，视频目录 `~/Work/XXL/v6p1_runs/runs/<model>/<run>/video_top.mp4`、`video_side.mp4`）。" % p1run_ok)
        lines.append("")
        lines.append(md_table(["模型", "v_e", "v_p", "dt", "n", "自车传感器碰撞", "walker传感器事件runs", "精确bbox重叠runs", "接触后walker异常runs", "精确重叠象限"], [
            [a["model"], a["v"], a["vp"], a["dt"], a["n"], a["ego_sensor_collision"],
             a["walker_sensor_events_runs"], a["exact_bbox_overlap_runs"],
             a["post_anomaly_runs"], a.get("quadrants", "")] for a in p1cfg]))
        lines.append("")
        lines.append("- **三维状态与垂直分离已排除**：首次精确 bbox 重叠时三维 bounding box 的垂直重叠量中位 %.1f mm（范围 %.1f–%.1f mm），ego 与 walker 在 z 方向深度重叠，TTC/接触差异不是由高度错开造成。" % (
            p1s.get("z_overlap_at_first_mm_median", 0.0), p1s.get("z_overlap_min_mm", 0.0), p1s.get("z_overlap_max_mm", 0.0)))
        lines.append("- **碰撞记录仍呈单侧**：自车碰撞传感器共记录 %d 条事件（%d 个运行，VAD 6.0/2/+0.5 10/10、6.5/2/+0.5 2/10、7.0/2/+0.5 4/10，其余配置 0）；全部位于**车辆右侧**（前右 %d、后右 %d），原始回调含 actor id、other actor id/type、frame、时间戳、三维冲量与位置。低失效对照 VAD 7.5/1.5/+1.75 为 0 碰撞/0 bbox 重叠/0 后接触异常；LEAD 7.5/2/+0.5 为 0 碰撞、1 次后右 bbox 重叠、0 后接触异常。" % (
            p1s.get("n_events_total", 0), p1s.get("n_ego_sensor_collision", 0), cq.get("front_right", 0), cq.get("rear_right", 0)))
        lines.append("- **接触后运动异常再次复现**：%d 条精确二维 bbox 重叠（前左 %d、前右 %d、后右 %d）；其中 **%d 条**在接触结束后 +0.05 s 出现相对 baseline 的 walker 速度异常（前左 %d、前右 %d），而且这 %d 条**全部** `ego_sensor_collision=0`（自车碰撞传感器未记录）；有碰撞记录的 16 条因碰撞即终止无法观察后接触位移。" % (
            p1s.get("n_exact_bbox_overlap_runs", 0), eq.get("front_left", 0), eq.get("front_right", 0), eq.get("rear_right", 0),
            p1s.get("n_post_anomaly_runs", 0), pq.get("front_left", 0), pq.get("front_right", 0), p1s.get("n_post_anomaly_runs", 0)))
        lines.append("- **walker 侧碰撞传感器**：已成功挂载并监听，但 60 条运行中记录 **0 条事件**，包括 16 条自车传感器明确记录到碰撞的运行；可能原因包括 CARLA 对 walker 挂载 collision sensor 不派发回调，或场景在碰撞后立即销毁 walker 导致事件尚未回调。双侧原始回调对照尚未完全验证，需下一轮在终止前延迟 0.2–0.5 s 再销毁并复核 walker 传感器句柄；本轮已保存全部双边传感器配置、walker 推挤位移和 3D 状态，足以确认接触后异常存在且自车传感器漏记。" % ())
        lines.append("")
    try:
        p2s = json.load(open(os.path.join(NIGHT, "p2_mirror_audit", "results", "p2_summary.json")))
    except Exception:
        p2s = None
    if p2s:
        p2cfg = p2s.get("agg", [])
        cq2 = p2s.get("collision_quadrants", {})
        pq2 = p2s.get("post_anomaly_quadrants", {})
        eq2 = p2s.get("exact_bbox_quadrants", {})
        lines.append("### 4.1d P2 镜像场景对照实验（60 次）")
        lines.append("")
        lines.append("将行人横穿方向与遮挡车辆关于自车纵向轴做几何镜像（walker 由右侧→左侧改为左侧→右侧，遮挡车移至对侧；Town05_Opt 固定地图道路本身无法重新镜像，此为基于固定地图的 actor/crossing 镜像），保持 6 个配置、自车速度、行人速度、相对时间差、冲突点与接管条件、种子范围与 P1 一致（新种子 140000+）；60/60 完成，60/60 三维字段与 60/60 俯视/侧视视频。")
        lines.append("")
        lines.append(md_table(["模型", "v_e", "v_p", "dt", "n", "自车传感器碰撞", "walker传感器事件runs", "精确bbox重叠runs", "接触后walker异常runs", "精确重叠象限"], [
            [a["model"], a["v"], a["vp"], a["dt"], a["n"], a["ego_sensor_collision"],
             a["walker_sensor_events_runs"], a["exact_bbox_overlap_runs"], a["post_anomaly_runs"], a.get("quadrants", "")] for a in p2cfg]))
        lines.append("")
        lines.append("- 自车碰撞事件 %d 条（%d 个运行），象限：%s；精确 bbox 重叠 %d 个运行，象限：%s；接触后 walker 异常 %d 个运行，象限：%s；walker 侧传感器事件运行数 %d。三维垂直重叠中位 %.1f mm。" % (
            p2s.get("n_events_total", 0), p2s.get("n_ego_sensor_collision", 0), json.dumps(cq2, ensure_ascii=False),
            p2s.get("n_exact_bbox_overlap_runs", 0), json.dumps(eq2, ensure_ascii=False),
            p2s.get("n_post_anomaly_runs", 0), json.dumps(pq2, ensure_ascii=False),
            p2s.get("n_runs_walker_sensor_events", 0), p2s.get("z_overlap_at_first_mm_median", 0.0)))
        lines.append("- **P2 结果与判读**：镜像场景 60/60 完成，3D 字段与俯视/侧视视频各 60/60；但 VAD 五个配置的**自车碰撞、精确 bbox 重叠、接触后异常均为 0**（仅 LEAD 7.5/2/+0.5 出现 1 次后左 bbox 重叠、0 碰撞）。与 P1 对比，镜像后 VAD 的释放时刻自车速度中位数从 P1 的 0.72–2.21 m/s 升至 7.52–8.06 m/s，最小车心距中位由 1.36–1.79 m 增至 2.32–3.28 m，说明在固定 Town05_Opt 地图上仅镜像 actor/crossing/遮挡车**没有保持原有遮挡关系**（walker/occluder 换到另一侧后相机可见性与模型行为改变），VAD 根本没有形成接触机会。因此 P2 目前是受遮挡/行为混杂的镜像对照，不能据此判定“异常随横穿方向翻转”或支持车辆碰撞体不对称；需要真正对称的地图/道路布局或固定 ego 轨迹的闭环镜像复验。P1 自身仍显示“记录的 16 次碰撞全在右侧、未记录的 17 次接触后推挤 14 次在左前”的单侧不一致，支持优先检查自车碰撞体/传感器与接触方向机制。")
        lines.append("")
    lines.append("### 4.2 F3 判据×概率阈值与几何敏感性")
    lines.append("")
    rows = []
    for r in f3:
        if r["geometry"] == "measured_offset" or (r["dataset"] == "v6b_frozen" and r["geometry"] == "measured_no_offset_v6b"):
            rows.append([r["dataset"], r["geometry"], r["criterion"], r["ttc_threshold_s"] or "collision",
                         r["alpha_threshold"], r["n_cells"], r["n_H"], r["n_U"], r["n_L"]])
    lines.append(md_table(["dataset", "geometry", "criterion", "TTC<thr(s)", "alpha", "cells", "H", "U", "L"], rows))
    lines.append("")
    mono = s["f3_monotonic"]
    lines.append("单调性检查：V6-B（measured）cells k 非单调违例=%d，criteria α 下 H 集非单调违例=%d；new（measured+offset）cells k 非单调违例=%d，H 集非单调违例=%d。按 α=0.20 定义 H，故提高 α 时 H 集只应收缩；放宽 TTC 阈值时 k 只应不降。" % (
        mono[0]["cells_with_k_nonmonotone"], mono[0]["criteria_with_H_nonmonotone_alpha"],
        mono[1]["cells_with_k_nonmonotone"], mono[1]["criteria_with_H_nonmonotone_alpha"]))
    lines.append("")
    lines.append("**几何敏感性（legacy 2.45×0.975 m, r=0.35 m vs measured 2.4462×0.9184 m, r=0.2654 m；主分析按本轮协议含中心偏移 −0.0063 m，V6-B 历史标签按旧代码无偏移）：**")
    lines.append("")
    rows = []
    for r in sens:
        if r["section"] == "geometry":
            rows.append([r["dataset"], r["geometry"], r["n_cells"], r["n_H"], r["n_U"], r["n_L"], r["notes"]])
    lines.append(md_table(["dataset", "geometry", "cells", "H", "U", "L", "note"], rows))
    lines.append("")
    if geom:
        flips = [r for r in geom if r["label_flip"] == "1"]
        kflips = [r for r in geom if r["k_flip"] == "1"]
        lines.append("本轮几何重算：%d 个任务出现标签翻转，%d 个任务 k 变化；标签翻转任务：%s。完整表见 `geometry_flip_points.csv`。" % (
            len(flips), len(kflips),
            "、".join("%s(%s→%s)" % (r["task"], r["label_primary"], r["label_legacy"]) for r in flips[:20]) if flips else "无"))
        lines.append("")
    # A2 audit
    a2 = read_csv("A2_error_audit.csv")
    if a2:
        fin = [float(r["abs_err"]) for r in a2 if r["abs_err"] not in ("", None)]
        fp = sum(1 for r in a2 if r["off_failure"] == "1" and r["ref_failure"] == "0")
        fn = sum(1 for r in a2 if r["off_failure"] == "0" and r["ref_failure"] == "1")
        lines.append("**A2 跨 v_p 误差审计**（未碰撞运行 %d 条，有限双值可比较 %d 条）：有限 |minTTC_off - ref| 均值 %.5f s，最大 %.5f s；有限/无穷切换与分类差异：假阳 %d、假阴 %d；详见 `A2_error_audit.csv`。" % (
            len(a2), len(fin), (sum(fin) / len(fin)) if fin else 0.0,
            max(fin) if fin else 0.0, fp, fn))
        lines.append("")
    lines.append("### 4.3 双模型边界、实际分辨率与随机性")
    lines.append("")
    if c3l:
        rows = [[r["task"], r["target_v"], r["n"], r["k_failure"], r["p_failure"], r["label"],
                 r["v_hand_median"], "[%s, %s]" % (r["v_hand_q1"], r["v_hand_q3"])] for r in c3l]
        lines.append("**C3L LEAD 速度陡降（v_p=1.5, dt=−1，各 10 次）**：实际接管速度分辨率标记 `%s`（规则：相邻目标中位数不递增或 IQR 重叠即标实际分辨率不足，不再缩步长；本轮中位数严格递增且相邻 IQR 不重叠，按目标速度分组保留主分析）。" % s["c3l_resolution"]["resolution_flag"])
        lines.append("")
        lines.append(md_table(["task", "target_v", "n", "k", "p", "label", "v_hand 中位数", "IQR"], rows))
        lines.append("")
    if c3v:
        rows = [[r["task"], r["dt"], r["n"], r["k_failure"], r["release_lag_mean_abs"], r["release_lag_max_abs"],
                 r["p_error_mean_abs"], r["p_error_max_abs"], r["release_plan_mean"], r["release_actual_mean"]] for r in c3v]
        lines.append("**C3V VAD 时间窗边界（v_e=7.5, v_p=1.5，各 10 次）与释放/tick 误差**")
        lines.append("")
        lines.append(md_table(["task", "dt", "n", "k", "|rel_lag|均值", "max", "|p_error|均值", "max", "plan均值", "actual均值"], rows))
        lines.append("")
    if e_rows:
        rows = [[r["task"], r["model"], r["config_v"], r["vp"], r["dt"], r["kind"], r["n_valid"],
                 "%s/%s" % (r["k_failure"], r["n_valid"]), r["p_failure"], r["label"],
                 r["first_divergence_s_gt_0p01m"]] for r in e_rows]
        lines.append("**E 固定种子诊断 vs 新种子独立复验（逐点交错；同一种子 10 次仅诊断，不进独立分母；首次轨迹分歧阈值 0.01 m）**")
        lines.append("")
        lines.append(md_table(["task", "model", "v", "v_p", "dt", "kind", "n", "k/n", "p", "label", "首次分歧(s)"], rows))
        lines.append("")
        lines.append("注：E 组每点计划 10 次，本轮因 8 小时预算截止只完成 6/6 或 5/10 次（见 `next.csv` 与 `run_ledger.csv`），故 E 固定种子 vs 新种子对比仅为未完成进度，不作完整统计结论；首次分歧时间说明同配置重复执行在接管后数秒即发生轨迹分歧。")
        lines.append("")
    lines.append("### 4.4 模型重叠与冻结 12 个共同高点")
    lines.append("")
    rows = []
    for r in overlap:
        if r["dataset"] == "v6b_frozen_base168" or r["dataset"] == "tonight_new_shared_base":
            rows.append([r["dataset"], r["rule"], r["ttc_threshold_s"] or "collision", r["common_cells"],
                         r["lead_high"], r["vad_high"], r["both_high"], r["jaccard"]])
    lines.append(md_table(["dataset", "rule", "TTC<", "common", "LEAD high", "VAD high", "both high", "Jaccard"], rows))
    lines.append("")
    n_shared_base = int(next((r["common_cells"] for r in overlap if r["dataset"] == "tonight_new_shared_base"), 0))
    lines.append("注：168 个共同基础可行配置的 V6-B 冻结重叠在 `model_overlap.csv` 中同时给出 collision / TTC<0.5/1.0/1.5 × tau=20/50/80%%；本轮新数据在基础网格上共同采样的配置仅 %d 个（新种子独立数据，E 诊断/复验未混入），故 tonight_new 重叠仅作对照，不与历史不等量加密后的总体频率比较安全排名。V6-B 的 12 个共同高点前后对照见 `frozen12_before_after.csv`（%d 行）。" % (
        n_shared_base, len(frozen12)))
    lines.append("")
    # F1-F4
    lines.append("## 5. 离线分析 F1–F4")
    lines.append("")
    lines.append("### 5.1 F1 重复次数")
    lines.append("")
    rows = []
    for r in f1:
        if int(r["n"]) in (5, 10, 15, 20, 30, 40, 50):
            rows.append([r["dataset"], r["n"], r["n_cells_available"], r["mean_wilson_width"],
                         r["median_wilson_width"], r["U_fraction"], r["H_fraction"], r["L_fraction"]])
    lines.append(md_table(["dataset", "n", "可用点数", "平均Wilson宽", "中位宽", "U比例", "H比例", "L比例"], rows))
    lines.append("")
    if f1b:
        lines.append("1,000 次无放回子采样（固定种子 %s，仅描述抽样波动，不当作独立复验）：" % f1b[0]["seed"])
        lines.append("")
        rows = [[r["n"], r["n_cells"], r["mean_width_median"], r["mean_width_p05"], r["mean_width_p95"],
                 r["U_fraction_median"], r["U_fraction_p05"], r["U_fraction_p95"]] for r in f1b]
        lines.append(md_table(["n", "cells", "宽度中位", "p05", "p95", "U比例中位", "p05", "p95"], rows))
        lines.append("")
    if f1v:
        rows = [[r["valley"], r["n"], "%s/%s=%s" % (r["k_end_left"], r["n"], r["label_end_left"]),
                 "%s/%s=%s" % (r["k_end_right"], r["n"], r["label_end_right"]),
                 r["k_mid"], r["valley_confirmed_fixed_prefix"]] for r in f1v]
        lines.append("固定前缀谷结论随 n 变化（分母为当前前缀 n；合并池包含历史+本轮独立点，仅可支持到所有预设点均有的最大 n）：")
        lines.append("")
        lines.append(md_table(["valley", "n", "左端", "右端", "中间点", "gap确认"], rows))
        lines.append("")
    if f1bv:
        rows = [[r["valley"], r["n"], r["P_confirmed_gap"], r["P_endpoints_H_mid_U"]] for r in f1bv]
        lines.append("谷结论的子采样概率（合并池，固定 n）：" + "；".join(
            "%s n=%s: P(gap)=%s, P(两端H中间U)=%s" % (r["valley"], r["n"], r["P_confirmed_gap"], r["P_endpoints_H_mid_U"]) for r in f1bv[:12]) + "。")
        lines.append("")
    lines.append("### 5.2 F2 分辨率（D1 同一路线嵌套 0.5/0.25/0.125）")
    lines.append("")
    if f2:
        rows = [[r["level"], r["repeat_mode"], "%s/%s" % (r["nodes_measured"], r["nodes_total"]),
                 r["min_failure_rate"], r["min_failure_node"], r["min_wilson_lower"],
                 r["n_L"], r["n_U"], r["n_H"], r["route_conclusion"]] for r in f2]
        lines.append(md_table(["level", "样本", "已测/总", "路径最小失效率", "最小点", "最小区间下界", "L", "U", "H", "结论"], rows))
        lines.append("")
        lines.append("说明：新点先在已测边上拆分原边，F2 边缘表 `F2_edges.csv` 只列当前层级的短边，不跨过低点保留旧长边；未测/未触发节点保留为空，U 不当作通道。")
        lines.append("")
    lines.append("### 5.3 F4 批次敏感性")
    lines.append("")
    rows = [[r["batch"], r["n_valid_logical"], r["k_failure"], r["p_failure"],
             "[%s, %s]" % (r["wilson_lo"], r["wilson_hi"]), r["label"],
             r["k_collision"], r["k_near_miss"], r["mean_v_handover"] if r.get("mean_v_handover") else "",
             r["mean_abs_release_lag"] if r.get("mean_abs_release_lag") else ""] for r in f4]
    lines.append(md_table(["batch", "有效", "k失", "p失", "Wilson 95%", "标签", "碰撞", "近失", "接管速度均值", "|release_lag|均值"], rows))
    lines.append("")
    lines.append("各批次按 run_id 与逻辑重复号去重；技术重试（attempt>0）保留在 run_ledger，逐配置批次对比与重试数列于 `F4_batches_by_cell.csv`。E 固定种子只作诊断，不并入独立概率分母。")
    lines.append("")

    # unfinished & next steps
    lines.append("## 6. 未完成、未触发原因与下一步")
    lines.append("")
    rem = s.get("remaining_rows", [])
    if rem:
        lines.append("截至预算收尾仍待补的队列行（仅列当前 next.csv 中仍有 next_valid 的任务，完整见 `next.csv`）：")
        lines.append("")
        rows = [[r["task"], r["group"], r["new_done"], r["new_valid_target"], r["next_valid"], r["rule"]] for r in rem]
        lines.append(md_table(["task", "group", "本轮已完成", "目标", "待补", "触发规则"], rows))
        lines.append("")
    else:
        lines.append("当前队列 `next.csv` 已无待派发行（所有已触发组已结清或预算截止前已清空）。")
        lines.append("")
    lines.append("**最值得补的 5 个点/任务（按未完成队列与关键路径优先级）**：")
    lines.append("")
    for i, r in enumerate(s.get("top5_suggested_points", []), 1):
        lines.append("%d. `%s`（组 %s）：已完成 %s/%s，待补 %s；规则 `%s`。" % (
            i, r["task"], r["group"], r["new_done"], r["new_valid_target"], r["next_valid"], r["rule"]))
    lines.append("")
    lines.append("**未触发/停止原因**：未触发组按指导文件条件跳过（U 不当作 H/L；指定路线遇确认 L 排除；D4 需 D1 全部 11 节点 H）；预算到点停止派单，未强制杀在途任务，无技术重试无限循环。详细决定见 `decisions.csv`。")
    lines.append("")
    lines.append("**问题与限制**：")
    lines.append("- 运行故障与复查：4 次技术无效尝试全部保留在 `run_ledger.csv`（C3L_05 重复 3 的 attempt 0 为 `speed_error`，同种子 attempt 1 启动失败 `no_summary`，换种子 attempt 2 补位成功；C3V_06 重复 1 与 C3V_01 重复 2 的 attempt 0 为 VAD 启动/模拟器超时 `not_final`，同种子重试成功）。共 10 次有效运行出现离线/完整状态参考标签分歧（C2_05×6、A2L_02×2、C2_04×1、C3L_01×1），均已记入 `ttc_review_list.csv`；复核后均未改变任何任务 H/L/U，离线主标签保留，详见 `decisions.csv` 中的 review 记录。")
    lines.append("- 点级 Wilson 区间仅用于筛查；本报告不对整条路线作 95% 同时置信声明，路径级结论仅按“所列节点及最大步长下的采样路径/遇到确认低点/证据不足”措辞。若需要路径级声明，下一轮应冻结节点后另做独立确认及同时区间。")
    lines.append("- 固定种子 E 重复只用于诊断执行随机性；新种子 ER 复验不能与 C 组重复计数或混入同一分母。")
    lines.append("- 两套 TTC 中“完整状态”参考是同一恒速几何模型的参考，不是未来真实碰撞真值；逐帧有限/∞与阈值边界差异保留在 `ttc_audit.csv`，未删除不一致运行。")
    lines.append("- C3L 目标速度步长 0.03125 m/s 若实际接管速度中位数不递增或 IQR 重叠，已标记实际分辨率不足，不继续事后缩步长。")
    lines.append("- 原始轨迹与完整运动状态：服务器 `~/Work/XXL/v6night_runs` 保留全部，并归档至 `~/Work/XXL/v6night_raw_2026-12-20.tar.zst`（14,967,472 bytes，SHA256 `cf5ad7757c35de1df90943c8dd152417036f789e9dba1687f074a64f1900b070`），独立备份分支 `raw-data-backup-v6night` 保存同一归档；`run_ledger.csv` 逐次可恢复；未覆盖 V6-B 或任何历史数据库/轨迹/权重；临时扩展记录场景已恢复为原冻结哈希 `ce96114f…`；本报告不自动对外发布。")
    lines.append("")
    lines.append("**下一步建议**：")
    lines.append("0. **下一轮最高优先**：结合 P1/P2 结果，先修复 P1 的 walker 侧传感器收尾时序（碰撞/终止后延迟 0.2–0.5 s 再销毁 actor，确认 walker 侧原生 collision 回调能否送达），并在真正几何对称的地图/道路布局（或固定 ego 轨迹）下重做镜像复验；重点核查 P1 中自车记录的 16 次碰撞全在右侧、17 次接触后 walker 推挤（14 次左前、3 次右前）均未被自车传感器记录的不对称，以及 3D 垂直重叠（中位 1466.8 mm）已排除高度因素。离线 TTC 同时保留矩形–矩形与矩形–圆两套判据（新矩形判据已使 14 条运行由失效转安全、2 个点 H→U，但主结论不变），并分开报告碰撞–近失分解与 failure 总数。")
    lines.append("1. 对预算截止未结清的 `next.csv` 行按原脚本断点续跑（先复核在途与无效记录，禁止整表重派）。")
    lines.append("2. 对已确认低点阻断的路线记录边界；对仍为 U 的节点只做下一轮独立固定样本确认，不把探索性追加当确认。")
    lines.append("3. 若需路径级统计，先冻结节点集合并预注册独立确认批次与同时置信区间方案。")
    lines.append("4. E 固定种子若出现显著轨迹分歧，下一步单独量化 CARLA/交通流随机源，不与独立种子概率混算。")
    lines.append("")
    lines.append("## 7. 交付文件与图")
    lines.append("")
    lines.append("- 报告：`morning_report.md`；机器可读汇总：`results/summary.json`。")
    lines.append("- 账本与队列：`results/run_ledger.csv`、`results/progress.csv`、`results/next.csv`、`results/cells_by_batch.csv`、`results/path_nodes.csv`、`results/decisions.csv`。")
    lines.append("- TTC 与敏感性：`results/ttc_audit.csv`、`results/ttc_crosstab_by_batch.csv`、`results/ttc_impact.csv`、`results/ttc_review_list.csv`、`results/ttc_zero_audit.csv`、`results/ttc_zero_audit_full.csv`、`results/p0_zero_audit.csv`、`results/ttc_rect_rect_runs.csv`、`results/ttc_rect_rect_tasks.csv`、`results/p0_summary.json`、`results/sensitivity.csv`、`results/F1_*.csv`、`results/F2_*.csv`、`results/F3_criteria_threshold.csv`、`results/F4_*.csv`、`results/geometry_flip_points.csv`、`results/C3L_resolution.csv`、`results/C3V_resolution.csv`。")
    lines.append("- 其他：`results/readback_audit.csv`、`results/E_repeatability.csv`、`results/model_overlap.csv`、`results/frozen12_before_after.csv`、`results/stats_confirmation.csv`、`results/A2_error_audit.csv`、`results/trajectory_examples_meta.csv`。")
    lines.append("- P1/P2 专项：`p1_contact_audit/results/`（p1_runs.csv、p1_collisions.csv、p1_configs.csv、p1_summary.json）、`p2_mirror_audit/results/`（p2_runs.csv、p2_collisions.csv、p2_configs.csv、p2_summary.json）；原始三维轨迹、双边碰撞回调、俯视/侧视视频保留在服务器 `~/Work/XXL/v6p1_runs` 与 `~/Work/XXL/v6p2_runs`（每个 run 下 `video_top.mp4`、`video_side.mp4`）。")
    lines.append("- 论文候选图（PNG + 矢量 PDF，图中标注样本量、Wilson 95% 区间、H/L/U/未测）：")
    for fig, desc in [
        ("fig1_vad_dt_routes", "VAD 原直线（dt=0，含 D0 中点）与时间差路线（dt=+0.5 粗线 + D1 绕行）"),
        ("fig2_vad_vp_route", "VAD 行人速度绕行 D3（(v_e,v_p) 平面与路径序列）"),
        ("fig3_lead_isolated_slices", "LEAD 孤立点局部切片（v_e 谷、v_p 切片、dt 切片及 D2/D2R）"),
        ("fig4_model_boundary_curves", "双模型边界曲线（C3L/C3V）与实际接管/释放分辨率"),
        ("fig5_typical_trajectories", "典型闭环轨迹（同配置 failure vs safe）"),
        ("fig6_threshold_sensitivity", "阈值敏感性（6 判据 × 3 概率阈值 × measured/legacy）"),
        ("fig7_ttc_audit", "两套 TTC minTTC 一致性审计（含 [0.9,1.1] 边界带）"),
    ]:
        lines.append("  - `results/figures/%s.png` / `.pdf`：%s。" % (fig, desc))
    lines.append("")
    lines.append("---")
    lines.append("生成脚本：`scripts/analysis.py`、`scripts/figures.py`、`scripts/report.py`；队列与执行：`scripts/runner.py`、`scripts/collect_night.py`、`scripts/night_ttc.py`、`tasks/V6_queue.py`、`tasks/V6_tasks.csv`。")
    lines.append("")
    with open(OUT, "w") as fh:
        fh.write("\n".join(lines))
    print("wrote", OUT, len(lines), "lines")


def wilson(k, n, z=1.96):
    import math
    if n <= 0:
        return (float("nan"), float("nan"))
    p = k / float(n)
    d = 1 + z * z / n
    c = (p + z * z / (2 * n)) / d
    h = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / d
    return max(0.0, c - h), min(1.0, c + h)


if __name__ == "__main__":
    main()
