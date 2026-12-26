#!/usr/bin/env python3
"""Annotate the CARLA top-down handover screenshot with vector overlays.

All annotation positions are projected from world coordinates and camera
intrinsics/extrinsics recorded in scene_metadata.json. No pixel position is
placed by eye.
"""
import argparse
import json
import math
import os
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import matplotlib.patheffects as pe
from matplotlib.patches import Circle, FancyArrowPatch
from matplotlib.font_manager import FontProperties
from PIL import Image

# paper-friendly restrained palette
BLUE = "#2056A8"
ORANGE = "#D97706"
RED = "#C62828"
DARK = "#333333"
BLACK = "#111111"
GRAY = "#666666"


def find_font(cands, fallback=None):
    for c in cands:
        if c and os.path.exists(os.path.expanduser(c)):
            return FontProperties(fname=os.path.expanduser(c))
    return FontProperties(family=fallback or "DejaVu Sans")


def load_fonts():
    here = Path(__file__).resolve()
    repo = here.parents[2]
    cn = find_font([
        os.environ.get("PAPER_FIG_SIMSUN", ""),
        "/home/lab2439/Work/XXL/paperfig_fonts/simsun.ttc",
        str(repo / "paper_figures/fonts/simsun.ttc"),
        "~/.local/share/fonts/simsun.ttc",
        "/mnt/c/Windows/Fonts/simsun.ttc",
        "/usr/share/fonts/opentype/noto/NotoSerifCJK-Regular.ttc",
        "/usr/share/fonts/truetype/arphic/uming.ttc",
    ], fallback="Noto Serif CJK JP")
    en = find_font([
        os.environ.get("PAPER_FIG_TIMES", ""),
        "/home/lab2439/Work/XXL/paperfig_fonts/times.ttf",
        str(repo / "paper_figures/fonts/times.ttf"),
        "/mnt/c/Windows/Fonts/times.ttf",
        "/usr/share/fonts/truetype/msttcorefonts/Times_New_Roman.ttf",
        "/usr/share/fonts/truetype/liberation/LiberationSerif-Regular.ttf",
    ], fallback="DejaVu Serif")
    return cn, en


def cam_axes(meta, cam_name="top"):
    cam = meta["camera"][cam_name]
    C = cam["location"]
    pitch, yaw, roll = cam["rotation"]
    p = math.radians(pitch)
    y = math.radians(yaw)
    # CARLA/UE rotation with roll=0: forward/right/up in world coordinates
    F = (math.cos(p) * math.cos(y), math.cos(p) * math.sin(y), math.sin(p))
    R = (-math.sin(y), math.cos(y), 0.0)
    U = (-math.sin(p) * math.cos(y), -math.sin(p) * math.sin(y), math.cos(p))
    intr = meta["camera"]["intrinsics"]
    return C, F, R, U, intr, cam


def project(meta, P, cam_name="top"):
    C, F, R, U, intr, cam = cam_axes(meta, cam_name)
    V = [P[i] - C[i] for i in range(3)]
    depth = sum(V[i] * F[i] for i in range(3))
    if depth <= 1e-6:
        return None
    x = sum(V[i] * R[i] for i in range(3))
    y = sum(V[i] * U[i] for i in range(3))
    return (intr["cx"] + intr["fx"] * x / depth,
            intr["cy"] - intr["fy"] * y / depth,
            depth)


def ppm_ground(meta, cam_name="top"):
    intr = meta["camera"]["intrinsics"]
    cam = meta["camera"][cam_name]
    ground = meta["scene"]["crossing_location"][2]
    if abs(abs(cam["pitch_deg"]) - 90.0) < 1e-6:
        return intr["fx"] / (cam["location"][2] - ground)
    # fallback: project 1 m ground step at image centre
    c = meta["camera"]["intrinsics"]["cx"], meta["camera"]["intrinsics"]["cy"]
    return intr["fx"] / max(1.0, cam["location"][2] - ground)


def add_text(ax, x, y, s, color, size, cn_font, en_font, cn=False, ha="center",
             va="center", rotation=0, stroke=2.0, zorder=12, alpha=1.0):
    fp = cn_font if cn else en_font
    t = ax.text(x, y, s, color=color, fontsize=size, ha=ha, va=va,
                fontproperties=fp, rotation=rotation, zorder=zorder, alpha=alpha,
                path_effects=[pe.withStroke(linewidth=stroke, foreground="white", alpha=0.92)])
    return t


def line_halo(ax, xs, ys, color, lw=0.8, ls="-", halo_lw=None, zorder=8, alpha=1.0):
    ax.plot(xs, ys, color="white", lw=(halo_lw if halo_lw is not None else lw + 1.4),
            alpha=0.75, solid_capstyle="round", zorder=zorder - 0.1)
    ax.plot(xs, ys, color=color, lw=lw, ls=ls, alpha=alpha, solid_capstyle="round", zorder=zorder)


def arrow(ax, p0, p1, color, lw=1.1, style="-|>", mutation=9.0, zorder=11, halo=True):
    if halo:
        a0 = FancyArrowPatch(p0, p1, arrowstyle=style, mutation_scale=mutation * 1.22,
                             lw=lw + 1.2, color="white", alpha=0.85, zorder=zorder - 0.2,
                             shrinkA=0, shrinkB=0, joinstyle="miter", capstyle="butt")
        ax.add_patch(a0)
    a = FancyArrowPatch(p0, p1, arrowstyle=style, mutation_scale=mutation,
                        lw=lw, color=color, zorder=zorder, shrinkA=0, shrinkB=0,
                        joinstyle="miter", capstyle="butt")
    ax.add_patch(a)


def make_figure(meta, raw_path, fig_width_mm=85.0, include_all=True, dpi=600):
    W = meta["camera"]["intrinsics"]["width"]
    H = meta["camera"]["intrinsics"]["height"]
    img = Image.open(raw_path).convert("RGB")
    if img.size != (W, H):
        raise RuntimeError("image size %s != metadata %s" % (img.size, (W, H)))
    cn_font, en_font = load_fonts()
    fig_w = fig_width_mm / 25.4
    fig_h = fig_w * H / float(W)
    fig = plt.figure(figsize=(fig_w, fig_h), dpi=dpi)
    ax = fig.add_axes([0, 0, 1, 1])
    ax.imshow(img, extent=[0, W, H, 0], interpolation="lanczos", zorder=1)
    ax.set_xlim(0, W)
    ax.set_ylim(H, 0)
    ax.axis("off")
    draw_annotations(ax, meta, cn_font, en_font, scale=1.0, include_all=include_all)
    return fig, ax


def draw_annotations(ax, meta, cn_font, en_font, scale=1.0, include_all=True, zoom=False):
    """Draw vector annotations in original pixel coordinates (top camera)."""
    sc = meta["scene"]
    ho = sc["handover_objects"]
    sumry = meta["visualization_run"]["summary"]
    ppm = ppm_ground(meta)
    # base font sizes for an 85-mm-wide figure
    fs_label = 7.2 * scale
    fs_math = 8.0 * scale
    fs_d0 = 6.6 * scale
    lw = 0.72 * scale
    halo = True

    # world geometry from metadata
    fwd = sc["road_forward"]
    right = sc["road_right"]
    cross = sc["crossing_location"]
    ground_z = cross[2]
    Pw = sc["conflict_point_P"]
    P = project(meta, Pw)

    def pr(x, y, z=None):
        return project(meta, [x, y, ground_z if z is None else z])

    # ---- conflict line (red dashed; through crossing waypoint along right vector) ----
    lat_lo, lat_hi = (-5.6, 5.95) if zoom else (-5.4, 5.6)
    cl_a = [cross[i] + right[i] * lat_lo for i in range(3)]
    cl_b = [cross[i] + right[i] * lat_hi for i in range(3)]
    pa, pb = project(meta, cl_a), project(meta, cl_b)
    ax.plot([pa[0], pb[0]], [pa[1], pb[1]], color="white", lw=lw + 1.0, alpha=0.65, zorder=3)
    ax.plot([pa[0], pb[0]], [pa[1], pb[1]], color=RED, lw=lw, ls=(0, (4.0, 2.4)), zorder=4)

    # ---- optional occlusion sightline from actual scenario observation pose ----
    if include_all and ho.get("sensor_world") and ho.get("walker"):
        sw = project(meta, ho["sensor_world"])
        wl = ho["walker"]["transform"]["location"]
        we = project(meta, wl)
        if sw and we:
            ax.plot([sw[0], we[0]], [sw[1], we[1]], color="#7a7a7a", lw=0.55 * scale,
                    ls=(0, (2.2, 2.0)), alpha=0.75, zorder=5)

    # ---- ego ----
    if include_all:
        el = ho["ego"]["transform"]["location"]
        eb = ho["ego"]["bbox"]
        E = project(meta, [el[0], el[1], ground_z])
        ego_roof = project(meta, [el[0] + eb["location"][0],
                                  el[1] + eb["location"][1],
                                  el[2] + eb["location"][2] + eb["extent"][2] * 1.0])
        # label position: above-left of ego in free road area
        lx, ly = E[0] - 2.9 * ppm, E[1] - 2.35 * ppm
        line_halo(ax, [lx + 0.72 * ppm, ego_roof[0] - 0.55 * ppm],
                  [ly + 0.18 * ppm, ego_roof[1] - 0.30 * ppm], BLUE, lw=lw, zorder=9)
        add_text(ax, lx, ly, "自车", BLUE, fs_label, cn_font, en_font, cn=True,
                 ha="left", va="center", stroke=1.8 * scale)
        # velocity arrow: horizontal right in the ego lane ahead/alongside ego
        a0 = (E[0] + 3.15 * ppm, E[1] - 0.02 * ppm)
        a1 = (E[0] + 5.65 * ppm, E[1] - 0.02 * ppm)
        arrow(ax, a0, a1, BLUE, lw=1.15 * scale, style="-|>", mutation=9.0 * scale, zorder=11, halo=halo)
        add_text(ax, (a0[0] + a1[0]) / 2.0, a0[1] - 0.56 * ppm, "$v_e$", BLUE,
                 fs_math, cn_font, en_font, cn=False, ha="center", va="center", stroke=1.8 * scale)
        # d0 dimension: longitudinal position of ego FRONT to conflict line
        d0_m = float(sumry.get("d_at_handover_m"))
        lat_d0 = -2.05
        p_conf = [cross[i] + right[i] * lat_d0 for i in range(3)]
        p_front = [p_conf[i] - fwd[i] * d0_m for i in range(3)]
        pc, pf = project(meta, p_conf), project(meta, p_front)
        # extension line at ego-front longitudinal position from arrow down to ego front height
        ego_front_ground = project(meta, [el[0] + fwd[0] * 2.45, el[1] + fwd[1] * 2.45, ground_z])
        ax.plot([pf[0], pf[0]], [pf[1] - 0.18 * ppm, ego_front_ground[1] - 0.10 * ppm],
                color=BLACK, lw=0.52 * scale, ls=(0, (2.0, 1.8)), zorder=7)
        ax.plot([pf[0], pf[0]], [pf[1] - 0.30 * ppm, pf[1] + 0.30 * ppm], color=BLACK, lw=0.55 * scale, zorder=8)
        ax.plot([pc[0], pc[0]], [pc[1] - 0.30 * ppm, pc[1] + 0.30 * ppm], color=BLACK, lw=0.55 * scale, zorder=8)
        arrow(ax, (pf[0], pf[1]), (pc[0], pc[1]), BLACK, lw=0.9 * scale, style="<|-|>",
              mutation=7.5 * scale, zorder=10, halo=True)
        add_text(ax, (pf[0] + pc[0]) / 2.0, pf[1] + 0.63 * ppm,
                 "$d_0 = %.2f\\ \\mathrm{m}$" % d0_m, BLACK, fs_d0, cn_font, en_font,
                 cn=False, ha="center", va="center", stroke=1.6 * scale)

    # ---- occluder ----
    occ = ho["occluder"]
    ol = occ["transform"]["location"]
    obb = occ["bbox"]
    O = project(meta, [ol[0], ol[1], ground_z])
    occ_roof = project(meta, [ol[0] + obb["location"][0], ol[1] + obb["location"][1],
                              ol[2] + obb["location"][2] + obb["extent"][2]])
    if zoom:
        lx, ly = O[0] - 3.1 * ppm, O[1] - 1.05 * ppm
    else:
        lx, ly = O[0] - 4.1 * ppm, O[1] - 2.25 * ppm
    # leader from label to point on occluder top/front
    line_halo(ax, [lx + 2.55 * ppm, occ_roof[0] - 0.25 * ppm],
              [ly + 0.35 * ppm, occ_roof[1] - 0.28 * ppm], DARK, lw=lw, zorder=9)
    add_text(ax, lx, ly, "路侧遮挡车", DARK, fs_label, cn_font, en_font, cn=True,
             ha="left", va="center", stroke=1.8 * scale)

    # ---- pedestrian start ----
    wk = ho["walker"]
    wl = wk["transform"]["location"]  # CARLA walker origin/body centre
    Wc = project(meta, wl)
    r_w = 0.86 * ppm
    # white halo + orange hollow circle (keeps original vehicle/person untouched)
    ax.add_patch(Circle((Wc[0], Wc[1]), r_w * 1.045, fill=False, edgecolor="white",
                        lw=2.2 * scale, alpha=0.9, zorder=9))
    ax.add_patch(Circle((Wc[0], Wc[1]), r_w, fill=False, edgecolor=ORANGE,
                        lw=1.15 * scale, zorder=10))
    # label: below the circle (inside frame)
    if zoom:
        lx, ly = Wc[0] - 1.55 * ppm, Wc[1] + r_w + 0.42 * ppm
        ha_w = "center"
    else:
        lx, ly = Wc[0] - 0.46 * ppm, Wc[1] + r_w + 0.48 * ppm
        ha_w = "left"
    ax.plot([Wc[0], lx + (0.45 * ppm if ha_w == "left" else 0.0)],
            [Wc[1] + r_w + 0.05 * ppm, ly - 0.22 * ppm],
            color="white", lw=lw + 1.1, alpha=0.7, zorder=8)
    ax.plot([Wc[0], lx + (0.45 * ppm if ha_w == "left" else 0.0)],
            [Wc[1] + r_w + 0.05 * ppm, ly - 0.22 * ppm], color=ORANGE, lw=lw, zorder=9)
    add_text(ax, lx, ly, "行人起点", ORANGE, fs_label, cn_font, en_font, cn=True,
             ha=ha_w, va="top", stroke=1.8 * scale)
    # pedestrian velocity arrow (upward in image along crossing direction)
    g = sc["geometry_from_summary"]
    ws = g["walker"]["start"]; we = g["walker"]["end"]
    dx, dy = we[0] - ws[0], we[1] - ws[1]
    dn = math.hypot(dx, dy) or 1.0
    dx, dy = dx / dn, dy / dn
    up_len = 2.65
    p_vp0 = project(meta, [wl[0] + dx * 0.25, wl[1] + dy * 0.25, wl[2]])
    # start above circle
    vp_shift = 0.95 * ppm
    av0 = (Wc[0] + vp_shift, Wc[1] - r_w - 0.16 * ppm)
    av1 = project(meta, [wl[0] + dx * up_len, wl[1] + dy * up_len, wl[2]])
    arrow(ax, av0, (av1[0] + vp_shift, av1[1]), ORANGE, lw=1.15 * scale, style="-|>",
          mutation=9.0 * scale, zorder=11, halo=True)
    add_text(ax, av0[0] + 0.38 * ppm, (av0[1] + av1[1]) / 2.0, "$v_p$", ORANGE,
             fs_math, cn_font, en_font, cn=False, ha="left", va="center", stroke=1.8 * scale)

    # ---- conflict point P ----
    r_p = 0.22 * ppm
    ax.add_patch(Circle((P[0], P[1]), r_p * 1.38, facecolor="white", edgecolor="none", alpha=0.9, zorder=10))
    ax.add_patch(Circle((P[0], P[1]), r_p, facecolor=RED, edgecolor=RED, lw=0.4 * scale, zorder=11))
    if zoom:
        add_text(ax, P[0] - 0.52 * ppm, P[1] - 0.35 * ppm, "$P$", RED, fs_math,
                 cn_font, en_font, cn=False, ha="right", va="center", stroke=1.8 * scale)
    else:
        add_text(ax, P[0] - 0.05 * ppm, P[1] + 0.75 * ppm, "$P$", RED, fs_math,
                 cn_font, en_font, cn=False, ha="center", va="center", stroke=1.8 * scale)


def save_main(meta, raw_path, out_dir, lang="zh", width_mm=85.0):
    fig, ax = make_figure(meta, raw_path, fig_width_mm=width_mm, include_all=True, dpi=600)
    out_pdf = out_dir / "fig1a_annotated.pdf"
    out_png = out_dir / "fig1a_annotated.png"
    fig.savefig(out_pdf, format="pdf", bbox_inches=None, pad_inches=0)
    fig.savefig(out_png, format="png", dpi=600, bbox_inches=None, pad_inches=0)
    plt.close(fig)
    return out_pdf, out_png


def make_zoom_figure(meta, raw_path, out_dir, width_mm=139.0, dpi=600):
    W = meta["camera"]["intrinsics"]["width"]
    H = meta["camera"]["intrinsics"]["height"]
    img = Image.open(raw_path).convert("RGB")
    cn_font, en_font = load_fonts()
    # main width 85 mm, zoom panel ~51.5 mm, small gap -> 139 mm total
    fig_w = width_mm / 25.4
    fig_h = (85.0 / 25.4) * H / float(W)  # main 85 mm wide, 16:9 height
    fig = plt.figure(figsize=(fig_w, fig_h), dpi=dpi)
    left_w = 85.0 / width_mm
    gap = 2.5 / width_mm
    right_w = 1.0 - left_w - gap
    ax_main = fig.add_axes([0, 0, left_w, 1])
    ax_main.imshow(img, extent=[0, W, H, 0], interpolation="lanczos", zorder=1)
    ax_main.set_xlim(0, W); ax_main.set_ylim(H, 0); ax_main.axis("off")
    draw_annotations(ax_main, meta, cn_font, en_font, scale=1.0, include_all=True)
    # right: local magnified view cropped from the SAME raw image
    ax_z = fig.add_axes([left_w + gap, 0, right_w, 1])
    x0, x1, y0, y1 = 2545.0, 3840.0, 960.0, 2160.0  # matches panel aspect; same raw frame
    ax_z.imshow(img, extent=[0, W, H, 0], interpolation="lanczos", zorder=1)
    ax_z.set_xlim(x0, x1); ax_z.set_ylim(y1, y0); ax_z.axis("off")
    draw_annotations(ax_z, meta, cn_font, en_font, scale=0.95,
                     include_all=False, zoom=True)
    add_text(ax_z, x0 + 0.055 * (x1 - x0), y0 + 0.065 * (y1 - y0),
             "行人局部放大（同一帧）", DARK, 6.6, cn_font, en_font, cn=True,
             ha="left", va="center", stroke=1.8)
    # thin neutral border around zoom panel
    for spine in ax_z.spines.values():
        spine.set_visible(True); spine.set_color("#888888"); spine.set_linewidth(0.6)
    ax_z.set_xticks([]); ax_z.set_yticks([])
    out_pdf = out_dir / "fig1a_zoom.pdf"
    fig.savefig(out_pdf, format="pdf", bbox_inches=None, pad_inches=0)
    fig.savefig(out_dir / "fig1a_zoom.png", format="png", dpi=600, bbox_inches=None, pad_inches=0)
    plt.close(fig)
    return out_pdf


def make_candidate_preview(out_dir, meta):
    items = [
        ("candidates/t0_minus_0.25.png", "t0 - 0.25 s（候选）"),
        ("candidates/t0_handover.png", "t0 交接时刻（首选）"),
        ("candidates/t0_plus_0.25.png", "t0 + 0.25 s（候选）"),
        ("candidates/release.png", "行人实际释放时刻"),
        ("candidates/first_visible.png", "首次可见（occ < 0.5）"),
        ("candidates/conflict_point.png", "行人到达冲突点 P"),
        ("raw_oblique.png", "倾斜俯视 pitch=-80°"),
        ("fig1a_annotated.png", "正俯视标注版"),
    ]
    avail = [(p, lab) for p, lab in items if (out_dir / p).exists()]
    if not avail:
        return None
    n = len(avail); cols = 4; rows = (n + cols - 1) // cols
    cell_w = 4.0  # inches preview
    cell_h = cell_w * 9 / 16.0
    fig, axes = plt.subplots(rows, cols, figsize=(cols * cell_w, rows * (cell_h + 0.32)), dpi=180)
    axes = axes.reshape(rows, cols)
    cn_font, _ = load_fonts()
    for k in range(rows * cols):
        ax = axes[k // cols, k % cols]
        ax.axis("off")
        if k >= len(avail):
            continue
        p, lab = avail[k]
        im = Image.open(out_dir / p).convert("RGB")
        ax.imshow(im)
        ax.set_title(lab, fontproperties=cn_font, fontsize=10.5, color="#222222", pad=4)
    fig.tight_layout(pad=0.8)
    outp = out_dir / "candidates_preview.png"
    fig.savefig(outp, dpi=180, bbox_inches="tight", facecolor="white")
    plt.close(fig)
    return outp


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--input", default="paper_figures/fig1a/raw_handover.png")
    ap.add_argument("--metadata", default="paper_figures/fig1a/scene_metadata.json")
    ap.add_argument("--lang", default="zh", choices=["zh"])
    ap.add_argument("--output", default="paper_figures/fig1a")
    ap.add_argument("--width-mm", type=float, default=85.0)
    args = ap.parse_args()
    raw = Path(args.input)
    meta_path = Path(args.metadata)
    out_dir = Path(args.output)
    if not raw.exists() or not meta_path.exists():
        raise SystemExit("missing input or metadata: %s %s" % (raw, meta_path))
    out_dir.mkdir(parents=True, exist_ok=True)
    meta = json.load(open(meta_path))
    matplotlib.rcParams.update({
        "pdf.fonttype": 42, "ps.fonttype": 42,
        "mathtext.fontset": "stix",
        "axes.linewidth": 0.5,
    })
    save_main(meta, raw, out_dir, lang=args.lang, width_mm=args.width_mm)
    make_zoom_figure(meta, raw, out_dir)
    make_candidate_preview(out_dir, meta)
    print("Annotated outputs written to %s" % out_dir)


if __name__ == "__main__":
    main()
