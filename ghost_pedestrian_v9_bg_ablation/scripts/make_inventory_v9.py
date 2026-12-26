#!/usr/bin/env python3
"""Create a compact raw-file inventory for all V9 attempts (server paths only)."""
import argparse, csv, hashlib, json, os

FILES = ["summary.json", "trace.jsonl", "trace_ext.jsonl", "bg_trace.jsonl",
         "vad_trace.jsonl", "v9_bg_events.jsonl", "v9_eval_meta.json",
         "eval.log", "run_meta.json"]

def sha(path):
    h = hashlib.sha256()
    try:
        with open(path, "rb") as f:
            for b in iter(lambda: f.read(1 << 20), b""):
                h.update(b)
        return h.hexdigest()
    except Exception:
        return ""

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--attempts", required=True)
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    rows = list(csv.DictReader(open(a.attempts)))
    fields = ["run_id", "case_id", "model", "traffic_condition", "phase", "attempt", "seed",
              "out_dir", "summary_status", "summary_bytes", "trace_bytes", "trace_ext_bytes",
              "bg_trace_bytes", "eval_log_bytes", "run_meta_bytes", "summary_sha256",
              "trace_sha256", "bg_trace_sha256", "run_meta_sha256"]
    out = []
    for r in rows:
        d = r["out_dir"]
        rec = {k: r.get(k, "") for k in ("run_id", "case_id", "model", "traffic_condition", "phase", "attempt", "seed", "out_dir")}
        for fn, col in (("summary.json", "summary_bytes"), ("trace.jsonl", "trace_bytes"),
                        ("trace_ext.jsonl", "trace_ext_bytes"), ("bg_trace.jsonl", "bg_trace_bytes"),
                        ("eval.log", "eval_log_bytes"), ("run_meta.json", "run_meta_bytes")):
            p = os.path.join(d, fn)
            rec[col] = os.path.getsize(p) if os.path.exists(p) else ""
        try:
            rec["summary_status"] = json.load(open(os.path.join(d, "summary.json"))).get("status", "")
        except Exception:
            rec["summary_status"] = "missing"
        rec["summary_sha256"] = sha(os.path.join(d, "summary.json"))
        rec["trace_sha256"] = sha(os.path.join(d, "trace.jsonl"))
        rec["bg_trace_sha256"] = sha(os.path.join(d, "bg_trace.jsonl"))
        rec["run_meta_sha256"] = sha(os.path.join(d, "run_meta.json"))
        out.append(rec)
    with open(a.out, "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=fields)
        w.writeheader(); w.writerows(out)
    print("wrote", a.out, len(out))

if __name__ == "__main__":
    main()
