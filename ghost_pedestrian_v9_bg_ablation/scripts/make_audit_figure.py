#!/usr/bin/env python3
"""Compose trial audit screenshots (ON/OFF handover and release) plus observed counts."""
import csv, json, os, sys
from PIL import Image, ImageDraw, ImageFont

V9 = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SHOTS = os.path.join(V9, "audit", "trials", "shots")
TRIALS = os.path.join(V9, "results", "trials_attempts.csv")

def get_trials():
    out = {}
    for r in csv.DictReader(open(TRIALS)):
        out[(r["case_id"], r["traffic_condition"])] = r
    return out

def main():
    trials = get_trials()
    # 2 cases x 2 conditions x 2 events; arrange as 2 cases stacked, each 2x2 (ON/OFF x handover/release)
    cell_w, cell_h = 640, 360
    label_h, pad = 30, 8
    W = cell_w * 2 + pad * 3
    H = (cell_h + label_h + pad) * 4 + pad
    canvas = Image.new("RGB", (W, H), "white")
    draw = ImageDraw.Draw(canvas)
    y = pad
    for case in ("B1", "A2"):
        for event in ("handover", "release"):
            for ci, cond in enumerate(("ON", "OFF")):
                key = (case, cond)
                r = trials.get(key)
                p = os.path.join(SHOTS, "%s_%s_%s.png" % (case, cond.lower(), event))
                im = Image.open(p).convert("RGB").resize((cell_w, cell_h))
                x = pad + ci * (cell_w + pad)
                canvas.paste(im, (x, y + label_h))
                extra = r.get("bg_max_extra_vehicles", "?") if cond == "ON" else r.get("bg_max_extra_vehicles", "?")
                if cond == "ON":
                    txt = "%s · %s · %s · max background vehicles=%s · valid=%s" % (
                        case, r.get("model", ""), cond, r.get("bg_max_extra_vehicles", "?"), r.get("count_valid", "?"))
                else:
                    txt = "%s · %s · %s · extra vehicles max=%s (all frames) · valid=%s" % (
                        case, r.get("model", ""), cond, r.get("bg_max_extra_vehicles", "?"), r.get("count_valid", "?"))
                if event == "handover":
                    txt += " · HANDOVER frame"
                else:
                    txt += " · RELEASE frame"
                draw.text((x + 4, y + 8), txt, fill="black")
            y += cell_h + label_h + pad
    out_png = os.path.join(V9, "audit", "background_verification_trial.png")
    canvas.save(out_png)
    print("wrote", out_png)

if __name__ == "__main__":
    main()
