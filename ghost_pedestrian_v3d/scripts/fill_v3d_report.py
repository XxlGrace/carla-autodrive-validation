#!/usr/bin/env python3
"""Assemble docs/EXPERIMENT_V3_D_REPORT.md from head/body and generated tables."""
import os

B = "/home/lab2439/Work/XXL/repo/carla-autodrive-validation/ghost_pedestrian_v3d"
R = B + "/results"
DOC = B.replace("/ghost_pedestrian_v3d", "") + "/docs/EXPERIMENT_V3_D_REPORT.md"
HEAD = "/tmp/v3d_report_head.md"
BODY = "/tmp/v3d_report_body.md"


def table_after(text, heading, stop=None):
    i = text.index(heading)
    j = text.index("\n|", i)
    lines = []
    for ln in text[j + 1:].splitlines():
        if not ln.startswith("|"):
            break
        lines.append(ln)
    return "\n".join(lines)


def block_until(text, start, ends):
    i = text.index(start)
    j = len(text)
    for e in ends:
        k = text.find(e, i + len(start))
        if k != -1:
            j = min(j, k)
    return text[i:j].strip()


def main():
    head = open(HEAD).read()
    head = head[:head.index("## 2. Experiment 1")]
    body = open(BODY).read()
    body = "## 2. Experiment 1 — behaviour transition maps\n\n" + body
    body = body.replace(
        "## 3.1 Physical conflict maps",
        "## 3. Experiment 2 — physics / behaviour decoupling\n\n"
        "### 3.1 Physical conflict maps")
    body = body.replace(
        "## 4.1 E3 design and deduplication",
        "## 4. Experiment 3 — E3-A/B/C/D\n\n"
        "### 4.1 E3 design and deduplication")
    body = body.replace("## 4.2 E3 results\n\n", "")
    body = body.replace("### 4.2 E3-A", "### 4.2 E3-A")
    body = body.replace("### 4.3 E3-B", "### 4.3 E3-B")
    txt = head + "\n" + body

    T = open(R + "/v3d_tables.md").read()
    E = open(R + "/e3_tables.md").read() if os.path.exists(R + "/e3_tables.md") else ""
    # P1/P2/P3
    txt = txt.replace("<!--P1-->",
                      table_after(T, "## P1 behaviour class"))
    txt = txt.replace("<!--P2-->",
                      table_after(T, "## P2 conflict-timing"))
    txt = txt.replace("<!--P3-->",
                      table_after(T, "## P3 fixed post-handover"))
    # P4 connectivity block
    blk = block_until(T, "## P4 connectivity", ["## "])
    txt = txt.replace("<!--P4-->", blk[blk.index("```"):])
    # Exp1 region tables
    for mark, head in (("<!--REGA-->", "### LEAD A v_e=7.0"),
                       ("<!--REGB-->", "### VAD B v_e=7.5"),
                       ("<!--REGC-->", "### LEAD C dt=-1")):
        blk = block_until(T, head, ["### ", "## "])
        txt = txt.replace(mark, blk[blk.index("\n|") + 1:])
    # Exp2
    fig = ("![physical maps](../ghost_pedestrian_v3d/results/figures/"
           "v3d_exp2_physical_maps.png)\n\n"
           "![prediction](../ghost_pedestrian_v3d/results/figures/"
           "v3d_exp2_prediction.png)\n")
    txt = txt.replace("<!--PHYSMAP-->", fig)
    # Exp2 text uses the body's prose; remove marker
    txt = txt.replace("<!--PHYSTEXT-->", "")
    # E3-C/D tables
    e3cd = ""
    if E:
        e3cd += "### 4.4 E3-C — independent confirmation of three 5-run cells\n\n"
        e3cd += table_after(E, "## E3-C") + "\n\n"
        e3cd += ("The 20 fresh-seed runs change the 5-run estimates but "
                 "keep all three cells high: 8/0 5/5 → 9/20 (14/25 = 56 %), "
                 "8/+0.5 5/5 → 7/20 (12/25 = 48 %), VAD 6.5/+0.5 3/5 → "
                 "13/20 (16/25 = 64 %). The historical 100 % at the two "
                 "LEAD cells was an optimistic 5-run estimate; the VAD "
                 "cell's D4 2/10 was a low seed block, and the E3-C fresh "
                 "seeds show 13/20. The cells remain high at 20 %, but the "
                 "exact rate is seed-sensitive (40–65 %).\n\n")
        e3cd += "### 4.5 E3-D — VAD late-band connection\n\n"
        e3cd += table_after(E, "## E3-D") + "\n\n"
        e3cd += ("E3-D fills the 7.625–7.875 gap at +1/+1.25 (all high) "
                 "and maps the +1.5 edge: 7.5/+1.5 0/10, 7.75/+1.5 2/5, "
                 "8/+1.5 15/20. The band is a diagonal strip, not a "
                 "rectangle; the 40 runs give 29/40 = 72.5 %.\n\n")
        e3cd += "![E3-A](../ghost_pedestrian_v3d/results/figures/v3d_e3a.png)\n\n"
        e3cd += "![E3-B](../ghost_pedestrian_v3d/results/figures/v3d_e3b.png)\n\n"
        e3cd += "![E3-D](../ghost_pedestrian_v3d/results/figures/v3d_e3d.png)\n"
    txt = txt.replace("<!--E3CD-->", e3cd)
    open(DOC, "w").write(txt)
    print("wrote", DOC, len(txt))


if __name__ == "__main__":
    main()
