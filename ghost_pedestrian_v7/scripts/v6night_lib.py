#!/usr/bin/env python3
"""Shared helpers for the V6 overnight independent workspace."""
import csv
import os
import sys
import xml.etree.ElementTree as ET

REPO = "/home/lab2439/Work/XXL/repo/carla-autodrive-validation"
NIGHT = REPO + "/ghost_pedestrian_v6night"
WORK = "/home/lab2439/Work/XXL/v6night_runs"
sys.path.insert(0, REPO + "/ghost_pedestrian_v1_2/scripts")
import gen_v12_routes as G  # noqa: E402

T = 3.0
TP = {1.0: 2.600, 1.5: 1.850, 1.75: 1.600, 2.0: 1.450,
      2.25: 1.350, 2.5: 1.250, 3.0: 1.100}


def fnum(s):
    return float(s)


def vp_key(vp):
    k = round(float(vp), 5)
    if k not in TP:
        raise KeyError("no Tp calibration for vp=%r" % vp)
    return k


def build_xml(name, out_dir, vp, delta_t, vref, tp, seed, t_approach=T):
    weather = "".join(' %s="%s"' % kv for kv in G.WEATHER)
    waypoints = "\n".join(
        '      <position x="%s" y="%s" z="0.0" />' % (x, y)
        for x, y in G.WAYPOINTS)
    return G.TPL.format(
        weather=weather, waypoints=waypoints, name=name,
        vp="%.5f" % vp, crossing="%.5f" % G.CROSSING_AHEAD,
        nose="%.5f" % G.OCCLUDER_NOSE,
        wstart="%.5f" % G.WALKER_START_OFF,
        wend="%.5f" % G.WALKER_END_OFF, seed=seed,
        d0="%.5f" % G.D0, dt="%+.5f" % delta_t,
        vref="%.5f" % vref, poff="%.5f" % G.P_OFF,
        tp="%.5f" % tp, ta="%.5f" % t_approach, out=out_dir)


def read_xml_params(path):
    root = ET.parse(path).getroot()
    sc = root.find(".//scenario")
    gp = sc.find("ghost_params")
    d = dict(gp.attrib)
    d["scenario_type"] = sc.attrib.get("type", "")
    d["scenario_name"] = sc.attrib.get("name", "")
    return d


def load_tasks():
    rows = []
    with open(NIGHT + "/tasks/V6_tasks.csv") as fh:
        for r in csv.DictReader(fh):
            r["initial_valid"] = int(r["initial_valid"])
            r["topup_valid"] = int(r["topup_valid"])
            r["order"] = int(r["order"])
            rows.append(r)
    return rows, {r["task"]: r for r in rows}


def manifest_row(task_row, logical_repeat, attempt, seed, wave, worker=""):
    task = task_row["task"]
    model = task_row["model"]
    v = float(task_row["v"])
    vp = float(task_row["vp"])
    dt = float(task_row["dt"])
    tp = TP[vp_key(vp)]
    rid = "v6n_%s_r%02d_a%d_s%d" % (task, int(logical_repeat), int(attempt), int(seed))
    out = os.path.join(WORK, "runs", model, rid)
    rp = os.path.join(WORK, "routes", model, rid + ".xml")
    os.makedirs(os.path.dirname(out), exist_ok=True)
    os.makedirs(os.path.dirname(rp), exist_ok=True)
    xml = build_xml("GP6N_%s_%s" % (model, rid), out, vp, dt, v, tp, seed, T)
    with open(rp, "w") as fh:
        fh.write(xml)
    key = ("v1.2_scheme_d_b130736|%s|v=%.5f|dt=%+.5f|vp=%.5f|T=%.5f"
           % (model, v, dt, vp, T))
    return {
        "task": task, "group": task_row["group"],
        "logical_repeat": int(logical_repeat), "attempt": int(attempt),
        "kind": task_row["kind"], "wave": wave, "worker": worker,
        "batch": "v6night",
        "model": model, "carla_version": "0.9.16", "run_id": rid,
        "seed": int(seed), "repeat": int(logical_repeat),
        "variable": "vref", "target_value": "%.5f" % v,
        "v_target": "%.5f" % v, "delta_t_target": "%+.5f" % dt,
        "vp": "%.5f" % vp, "tp": "%.5f" % tp, "route_xml": rp,
        "out_dir": out, "t_approach": "%.5f" % T, "config_key": key,
    }


def seed_for(task_row, logical_repeat, attempt):
    """Distinct unused seeds >= 60000.  Fixed-seed diagnostics keep one seed
    per point for all repeats and retries; other tasks keep the same seed for
    technical attempt 1 (same-seed retry) and use a replacement seed (+5) for
    the final allowed retry (attempt=2)."""
    base = int(task_row["seed_base"])
    if task_row["kind"] == "fixed":
        return base
    return base + int(logical_repeat) * 10 + (0 if int(attempt) <= 1 else 5)


MANIFEST_FIELDS = [
    "task", "group", "logical_repeat", "attempt", "kind", "wave", "worker",
    "batch", "model", "carla_version", "run_id", "seed", "repeat", "variable",
    "target_value", "v_target", "delta_t_target", "vp", "tp", "route_xml",
    "out_dir", "t_approach", "config_key",
]
