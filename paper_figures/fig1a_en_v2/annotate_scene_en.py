#!/usr/bin/env python3
"""Generate English vector annotations for Fig.1(a) v2 from the raw 4K capture.

All geometric anchors (ego/occluder/pedestrian/P/conflict line/d0 endpoints and
speed arrows) are projected from the recorded world coordinates through the
selected camera's exact intrinsics/extrinsics. No old-pixel coordinates or old
annotated images are used. Labels are English only; PDF text/arrows/circles are
vector objects over the untouched raw screenshot.
"""
import argparse, datetime, hashlib, json, math, os, sys
from pathlib import Path
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import matplotlib.patheffects as pe
from matplotlib.patches import Circle, FancyArrowPatch
from matplotlib.font_manager import FontProperties
from PIL import Image

BLUE = "#1657B0"
ORANGE = "#D97706"
RED = "#C62828"
DARK = "#252525"
BLACK = "#252525"


def sha256(path):
    h = hashlib.sha256()
    with open(path, "rb") as fh:
        for b in iter(lambda: fh.read(1 << 20), b""):
            h.update(b)
    return h.hexdigest()


def find_font(paths, fallback="DejaVu Sans"):
    for p in paths:
        if p and os.path.exists(os.path.expanduser(p)):
            return FontProperties(fname=os.path.expanduser(p)), os.path.expanduser(p)
    return FontProperties(family=fallback), None


def load_fonts():
    label, label_path = find_font([
        os.environ.get("PAPER_FIG_ARIAL", ""),
        "/mnt/c/Windows/Fonts/arial.ttf",
        "/usr/share/fonts/truetype/msttcorefonts/Arial.ttf",
        "/usr/share/fonts/truetype/liberation2/LiberationSans-Regular.ttf",
        "/usr/share/fonts/truetype/liberation/LiberationSans-Regular.ttf",
        "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf",
    ], fallback="DejaVu Sans")
    mathfp, math_path = find_font([
        os.environ.get("PAPER_FIG_TIMES", ""),
        "/home/lab2439/Work/XXL/paperfig_fonts/times.ttf",
        "/usr/share/fonts/truetype/liberation2/LiberationSerif-Regular.ttf",
        "/usr/share/fonts/truetype/dejavu/DejaVuSerif.ttf",
    ], fallback="DejaVu Serif")
    return label, label_path, mathfp, math_path


def cam_axes(meta):
    cam = meta["camera"]
    C = cam["location"]
    pitch, yaw, roll = cam["rotation"]
    p, y, r = math.radians(pitch), math.radians(yaw), math.radians(roll)
    F = (math.cos(p) * math.cos(y), math.cos(p) * math.sin(y), math.sin(p))
    R0 = (-math.sin(y), math.cos(y), 0.0)
    U0 = (-math.sin(p) * math.cos(y), -math.sin(p) * math.sin(y), math.cos(p))
    R = tuple(math.cos(r) * R0[i] + math.sin(r) * U0[i] for i in range(3))
    U = tuple(-math.sin(r) * R0[i] + math.cos(r) * U0[i] for i in range(3))
    intr = cam["intrinsics"]
    return C, F, R, U, intr


def project(meta, P):
    C, F, R, U, intr = cam_axes(meta)
    V = [P[i] - C[i] for i in range(3)]
    depth = sum(V[i] * F[i] for i in range(3))
    if depth <= 1e-6:
        raise RuntimeError("point behind camera: %s depth=%s" % (P, depth))
    x = sum(V[i] * R[i] for i in range(3))
    y = sum(V[i] * U[i] for i in range(3))
    return (intr["cx"] + intr["fx"] * x / depth,
            intr["cy"] - intr["fy"] * y / depth,
            depth)


def off(meta, center, fwd_m, right_m, dz=0.0):
    sc = meta["scene"]
    f = sc["road_forward"]; r = sc["road_right"]
    return [center[i] + f[i] * fwd_m + r[i] * right_m + (dz if i == 2 else 0.0) for i in range(3)]


def bbox_center_world(obj):
    loc = obj["transform"]["location"]
    yaw = math.radians(obj["transform"]["rotation"][1])
    bb = obj["bbox"]; bl = bb["location"]
    return [loc[0] + math.cos(yaw) * bl[0] - math.sin(yaw) * bl[1],
            loc[1] + math.sin(yaw) * bl[0] + math.cos(yaw) * bl[1],
            loc[2] + bl[2]]


def line_halo(ax, xs, ys, color, lw=0.75, ls="-", halo_lw=None, zorder=8, alpha=1.0):
    ax.plot(xs, ys, color="white", lw=(halo_lw if halo_lw is not None else lw + 1.4),
            alpha=0.72, solid_capstyle="round", zorder=zorder - 0.1)
    ax.plot(xs, ys, color=color, lw=lw, ls=ls, alpha=alpha,
            solid_capstyle="round", zorder=zorder)


def arrow(ax, p0, p1, color, lw=1.0, style="-|>", mutation=8.5, zorder=11, halo=True):
    if halo:
        a0 = FancyArrowPatch(p0, p1, arrowstyle=style, mutation_scale=mutation * 1.2,
                             lw=lw + 1.15, color="white", alpha=0.82, zorder=zorder - 0.2,
                             shrinkA=0, shrinkB=0, joinstyle="miter", capstyle="butt")
        ax.add_patch(a0)
    a = FancyArrowPatch(p0, p1, arrowstyle=style, mutation_scale=mutation,
                        lw=lw, color=color, zorder=zorder, shrinkA=0, shrinkB=0,
                        joinstyle="miter", capstyle="butt")
    ax.add_patch(a)


def add_text(ax, x, y, s, color, size, fp, ha="center", va="center",
             rotation=0.0, stroke=1.22, zorder=13, linespacing=1.08):
    t = ax.text(x, y, s, color=color, fontsize=size, ha=ha, va=va,
                fontproperties=fp, rotation=rotation, zorder=zorder,
                linespacing=linespacing,
                path_effects=[pe.withStroke(linewidth=stroke, foreground="white", alpha=0.92)])
    return t


def text_bbox_data(ax, text_artist):
    """Return (x0, x1, y0, y1) of a text artist in image pixel coordinates (y down)."""
    fig = ax.figure
    try:
        renderer = fig.canvas.get_renderer()
    except Exception:
        fig.canvas.draw()
        renderer = fig.canvas.get_renderer()
    bb = text_artist.get_window_extent(renderer=renderer)
    inv = ax.transData.inverted()
    pts = inv.transform([[bb.x0, bb.y0], [bb.x1, bb.y0],
                         [bb.x0, bb.y1], [bb.x1, bb.y1]])
    xs = pts[:, 0]; ys = pts[:, 1]
    return float(xs.min()), float(xs.max()), float(ys.min()), float(ys.max())


def build_annotations(meta, include_distance=False, d0_round=2):
    """Draw on current axes; return metadata dictionary of drawn annotations."""
    ax = plt.gca()
    cam = meta["camera"]
    sc = meta["scene"]
    ho = sc["handover_objects"]
    geom = sc["geometry_from_summary"]
    W = cam["intrinsics"]["width"]; H = cam["intrinsics"]["height"]
    ground_z = sc["crossing_location"][2]
    fwd = sc["road_forward"]; right = sc["road_right"]
    cross = sc["crossing_location"]; Pw = sc["conflict_point_P"]
    summary = meta["visualization_run"]["summary"]
    d0_m = float(summary.get("d_at_handover_m"))
    font_label, font_label_path, font_math, font_math_path = load_fonts()
    fs_label = 8.0
    fs_math = 9.3
    fs_d0 = 8.2
    lw = 0.72
    ann = {
        "camera_tag": cam.get("tag"),
        "source_resolution": [W, H],
        "paper_column_width_mm": 85.0,
        "fonts": {"label": font_label_path or "DejaVu Sans", "math": "STIX (mathtext)"},
        "styles": {"blue": BLUE, "orange": ORANGE, "red": RED, "dark": DARK, "black": BLACK},
        "font_sizes_pt": {"label": fs_label, "math": fs_math, "d0": fs_d0},
        "text_stroke_pt": 1.22,
        "walker_circle_linewidth_pt": {"white_halo": 1.35, "orange": 0.78},
        "distance_d0_m": d0_m, "include_distance_value": bool(include_distance),
        "annotations": {},
    }
    A = ann["annotations"]

    # ---- conflict line (red dashed, through P, perpendicular to road forward) ----
    lat_lo, lat_hi = -5.2, 5.7
    cl_a = [cross[i] + right[i] * lat_lo for i in range(3)]
    cl_b = [cross[i] + right[i] * lat_hi for i in range(3)]
    pa, pb = project(meta, cl_a), project(meta, cl_b)
    ax_plot(ax_cl := plt.gca(), [pa[0], pb[0]], [pa[1], pb[1]], RED, lw=lw,
            ls=(0, (4.2, 2.4)), zorder=4)
    # English label for the conflict line, placed near its upper end in open road.
    cl_label_world = [cross[i] + right[i] * (-4.70) + fwd[i] * (-0.70) for i in range(3)]
    cll = project(meta, cl_label_world)
    cl_text = add_text(plt.gca(), cll[0], cll[1], "Conflict line", RED, fs_label, font_label,
                       ha="right", va="center")
    cx0, cx1, cy0, cy1 = text_bbox_data(ax, cl_text)
    A["conflict_line"] = {"label": "Conflict line", "color": RED, "linestyle": "dashed",
                          "through_world": Pw,
                          "endpoint_a_world": cl_a, "endpoint_b_world": cl_b,
                          "endpoint_a_px": [pa[0], pa[1]], "endpoint_b_px": [pb[0], pb[1]],
                          "label_anchor_world": cl_label_world,
                          "label_pixel": [cll[0], cll[1]], "ha": "right",
                          "text_bbox_pixel": [cx0, cy0, cx1, cy1]}

    # ---- conflict point P ----
    Pp = project(meta, Pw)
    P_right = project(meta, [Pw[i] + right[i] * 0.28 for i in range(3)])
    r_p = max(7.0, math.hypot(P_right[0] - Pp[0], P_right[1] - Pp[1]))
    ax.add_patch(Circle((Pp[0], Pp[1]), r_p * 1.35, facecolor="white", edgecolor="none",
                        alpha=0.9, zorder=10))
    ax.add_patch(Circle((Pp[0], Pp[1]), r_p, facecolor=RED, edgecolor=RED,
                        lw=0.35, zorder=11))
    p_label_world = off(meta, Pw, -0.68, -0.56, dz=0.0)
    Pl = project(meta, p_label_world)
    add_text(plt.gca(), Pl[0], Pl[1], "$P$", RED, fs_math, font_math,
             ha="center", va="center", zorder=13)
    A["conflict_point_P"] = {"label": "$P$", "world": Pw, "pixel": [Pp[0], Pp[1]],
                             "radius_px": r_p, "color": RED,
                             "label_pixel": [Pl[0], Pl[1]], "ha": "center", "va": "center"}

    # ---- ego vehicle label ----
    ego = ho["ego"]
    ego_c = bbox_center_world(ego)
    ego_roof = [ego_c[0], ego_c[1], ego_c[2] + ego["bbox"]["extent"][2] * 0.75]
    Ep = project(meta, ego_roof)
    ego_label_world = off(meta, [ego_c[0], ego_c[1], ground_z], -3.15, -3.85)
    El = project(meta, ego_label_world)
    ego_text = add_text(plt.gca(), El[0], El[1], "Ego vehicle", BLUE, fs_label, font_label,
                        ha="left", va="center")
    ex0, ex1, ey0, ey1 = text_bbox_data(ax, ego_text)
    ego_leader_start = (0.40 * ex0 + 0.60 * ex1, ey1 + 12.0)
    line_halo(plt.gca(), [ego_leader_start[0], Ep[0]], [ego_leader_start[1], Ep[1]],
              BLUE, lw=lw, zorder=9)
    A["ego"] = {"label": "Ego vehicle", "color": BLUE,
                "target_world": ego_roof, "target_pixel": [Ep[0], Ep[1]],
                "label_anchor_world": ego_label_world,
                "label_pixel": [El[0], El[1]], "ha": "left",
                "text_bbox_pixel": [ex0, ey0, ex1, ey1],
                "leader_start_pixel": [ego_leader_start[0], ego_leader_start[1]]}

    # ---- v_e arrow (target speed along road forward, placed ahead of ego) ----
    ve_w0 = off(meta, [ego_c[0], ego_c[1], ground_z], 3.35, 0.0)
    ve_w1 = off(meta, [ego_c[0], ego_c[1], ground_z], 6.55, 0.0)
    ve0, ve1 = project(meta, ve_w0), project(meta, ve_w1)
    arrow(plt.gca(), (ve0[0], ve0[1]), (ve1[0], ve1[1]), BLUE, lw=1.15, zorder=11)
    ve_label_world = off(meta, [ego_c[0], ego_c[1], ground_z], 4.95, -0.72)
    vel = project(meta, ve_label_world)
    add_text(plt.gca(), vel[0], vel[1], "$v_e$", BLUE, fs_math, font_math,
             ha="center", va="center")
    A["v_e"] = {"label": "$v_e$", "color": BLUE, "meaning": "target ego speed 7.5 m/s",
                "start_world": ve_w0, "end_world": ve_w1,
                "start_pixel": [ve0[0], ve0[1]], "end_pixel": [ve1[0], ve1[1]],
                "label_pixel": [vel[0], vel[1]]}

    # ---- occluding parked vehicle label ----
    occ = ho["occluder"]
    occ_c = bbox_center_world(occ)
    occ_roof = [occ_c[0], occ_c[1], occ_c[2] + occ["bbox"]["extent"][2] * 0.75]
    Op = project(meta, occ_roof)
    occ_label_world = off(meta, [occ_c[0], occ_c[1], ground_z], -6.25, -3.55)
    Ol = project(meta, occ_label_world)
    occ_text = add_text(plt.gca(), Ol[0], Ol[1], "Parked\noccluding vehicle", DARK,
                        fs_label, font_label, ha="left", va="center")
    ox0, ox1, oy0, oy1 = text_bbox_data(ax, occ_text)
    occ_leader_start = (0.50 * ox0 + 0.50 * ox1, oy1 + 12.0)
    line_halo(plt.gca(), [occ_leader_start[0], Op[0]],
              [occ_leader_start[1], Op[1]], DARK, lw=lw, zorder=9)
    A["occluder"] = {"label": "Parked\noccluding vehicle", "color": DARK,
                     "target_world": occ_roof, "target_pixel": [Op[0], Op[1]],
                     "label_anchor_world": occ_label_world,
                     "label_pixel": [Ol[0], Ol[1]], "ha": "left",
                     "text_bbox_pixel": [ox0, oy0, ox1, oy1],
                     "leader_start_pixel": [occ_leader_start[0], occ_leader_start[1]]}

    # ---- pedestrian starting position ----
    walker = ho["walker"]
    wk_loc = walker["transform"]["location"]
    Wp = project(meta, [wk_loc[0], wk_loc[1], wk_loc[2]])
    W_right = project(meta, [wk_loc[0] + right[0] * 0.72, wk_loc[1] + right[1] * 0.72, wk_loc[2]])
    r_w = max(10.0, math.hypot(W_right[0] - Wp[0], W_right[1] - Wp[1])) * 1.15
    ax.add_patch(Circle((Wp[0], Wp[1]), r_w * 1.05, fill=False, edgecolor="white",
                        lw=1.35, alpha=0.9, zorder=9))
    ax.add_patch(Circle((Wp[0], Wp[1]), r_w, fill=False, edgecolor=ORANGE,
                        lw=0.78, zorder=10))
    # label to lower-right of pedestrian in clean sidewalk/grass area
    wk_label_world = off(meta, [wk_loc[0], wk_loc[1], ground_z], -4.65, 2.55)
    Wl = project(meta, wk_label_world)
    wk_text = add_text(plt.gca(), Wl[0], Wl[1], "Pedestrian\nstarting position", ORANGE,
                       fs_label, font_label, ha="left", va="top")
    wx0, wx1, wy0, wy1 = text_bbox_data(ax, wk_text)
    wk_leader_end = (wx0 + 6.0, wy0 - 10.0)
    vx, vy = wk_leader_end[0] - Wp[0], wk_leader_end[1] - Wp[1]
    vn = math.hypot(vx, vy) or 1.0
    wk_leader_start = (Wp[0] + vx / vn * (r_w + 6.0), Wp[1] + vy / vn * (r_w + 6.0))
    line_halo(plt.gca(), [wk_leader_start[0], wk_leader_end[0]],
              [wk_leader_start[1], wk_leader_end[1]], ORANGE, lw=lw, zorder=9)
    A["walker_start"] = {"label": "Pedestrian\nstarting position", "color": ORANGE,
                         "world": [wk_loc[0], wk_loc[1], wk_loc[2]],
                         "pixel": [Wp[0], Wp[1]], "circle_radius_px": r_w,
                         "circle_radius_world_m": 0.72 * 1.15,
                         "label_anchor_world": wk_label_world,
                         "label_pixel": [Wl[0], Wl[1]], "ha": "left", "va": "top",
                         "text_bbox_pixel": [wx0, wy0, wx1, wy1],
                         "leader_start_pixel": [wk_leader_start[0], wk_leader_start[1]],
                         "leader_end_pixel": [wk_leader_end[0], wk_leader_end[1]]}

    # ---- v_p arrow (planned crossing direction; clip space) ----
    ws = geom["walker"]["start"]; we = geom["walker"]["end"]
    dx, dy = we[0] - ws[0], we[1] - ws[1]
    dn = math.hypot(dx, dy) or 1.0
    ux, uy = dx / dn, dy / dn
    vp_fwd_off = 0.62
    vp_w0 = [wk_loc[0] + ux * 0.45 + fwd[0] * vp_fwd_off,
             wk_loc[1] + uy * 0.45 + fwd[1] * vp_fwd_off, wk_loc[2] + 0.05]
    vp_w1 = [wk_loc[0] + ux * 3.05 + fwd[0] * vp_fwd_off,
             wk_loc[1] + uy * 3.05 + fwd[1] * vp_fwd_off, wk_loc[2] + 0.05]
    vp0, vp1 = project(meta, vp_w0), project(meta, vp_w1)
    arrow(plt.gca(), (vp0[0], vp0[1]), (vp1[0], vp1[1]), ORANGE, lw=1.15, zorder=11)
    vp_label_world = [wk_loc[0] + ux * 2.55 + fwd[0] * (vp_fwd_off + 1.00),
                      wk_loc[1] + uy * 2.55 + fwd[1] * (vp_fwd_off + 1.00),
                      wk_loc[2] + 0.05]
    vpl = project(meta, vp_label_world)
    add_text(plt.gca(), vpl[0], vpl[1], "$v_p$", ORANGE, fs_math, font_math,
             ha="center", va="center")
    A["v_p"] = {"label": "$v_p$", "color": ORANGE, "meaning": "preset pedestrian speed 1.5 m/s direction",
                "start_world": vp_w0, "end_world": vp_w1,
                "start_pixel": [vp0[0], vp0[1]], "end_pixel": [vp1[0], vp1[1]],
                "label_pixel": [vpl[0], vpl[1]]}

    # ---- d0 dimension (ego FRONT longitudinal position -> conflict line) ----
    lat_d0 = -2.05
    p_conf = [cross[i] + right[i] * lat_d0 for i in range(3)]
    p_front = [p_conf[i] - fwd[i] * d0_m for i in range(3)]
    pc, pf = project(meta, p_conf), project(meta, p_front)
    # ego front ground point (front bumper centre)
    ego_yaw = math.radians(ego["transform"]["rotation"][1])
    hl = ego["bbox"]["extent"][0]
    eg_front = [ego_c[0] + fwd[0] * hl, ego_c[1] + fwd[1] * hl, ground_z]
    efp = project(meta, eg_front)
    # dashed extension at ego-front longitudinal position
    line_halo(plt.gca(), [pf[0], efp[0]], [pf[1], efp[1]], BLACK, lw=0.55,
              ls=(0, (2.0, 1.8)), zorder=7)
    # short extension/tick at conflict-line end toward P (keeps conflict line prominent)
    p_conf2 = [cross[i] + right[i] * (lat_d0 - 0.55) for i in range(3)]
    pc2 = project(meta, p_conf2)
    line_halo(plt.gca(), [pc[0], pc2[0]], [pc[1], pc2[1]], BLACK, lw=0.55,
              ls=(0, (2.0, 1.8)), zorder=7)
    # double-headed arrow
    arrow(plt.gca(), (pf[0], pf[1]), (pc[0], pc[1]), BLACK, lw=1.0,
          style="<|-|>", mutation=8.2, zorder=10, halo=True)
    d0_frac = 0.66
    d0_mid_world = off(meta,
        [p_front[0] + d0_frac * (p_conf[0] - p_front[0]),
         p_front[1] + d0_frac * (p_conf[1] - p_front[1]), ground_z],
        0.0, -0.95)
    d0m = project(meta, d0_mid_world)
    d0_text = ("$d_0 = %.2f\\ \\mathrm{m}$" % d0_m) if include_distance else "$d_0$"
    d0_artist = add_text(plt.gca(), d0m[0], d0m[1], d0_text, BLACK, fs_d0, font_math,
                         ha="center", va="center")
    dx0, dx1, dy0, dy1 = text_bbox_data(ax, d0_artist)
    A["d0"] = {"label": d0_text, "color": BLACK,
               "value_m": d0_m, "ego_front_longitudinal_world": p_front,
               "conflict_line_end_world": p_conf,
               "start_pixel": [pf[0], pf[1]], "end_pixel": [pc[0], pc[1]],
               "ego_front_ground_world": eg_front, "ego_front_ground_pixel": [efp[0], efp[1]],
               "arrow_world_start": p_front, "arrow_world_end": p_conf,
               "label_pixel": [d0m[0], d0m[1]], "lat_offset_m": lat_d0,
               "text_bbox_pixel": [dx0, dy0, dx1, dy1],
               "text": ("d0 = %.2f m" % d0_m) if include_distance else "d0"}
    return ann


def ax_plot(ax, xs, ys, color, lw=0.7, ls="-", zorder=4):
    ax.plot(xs, ys, color="white", lw=lw + 1.0, alpha=0.65, zorder=zorder - 0.5,
            solid_capstyle="round")
    ax.plot(xs, ys, color=color, lw=lw, ls=ls, zorder=zorder, solid_capstyle="round")


def render(meta, raw_path, out_pdf, out_png, include_distance, fig_width_mm=85.0, dpi=600):
    W = meta["camera"]["intrinsics"]["width"]; H = meta["camera"]["intrinsics"]["height"]
    img = Image.open(raw_path).convert("RGB")
    if img.size != (W, H):
        raise RuntimeError("raw image size %s != metadata %s" % (img.size, (W, H)))
    matplotlib.rcParams["mathtext.fontset"] = "stix"
    matplotlib.rcParams["mathtext.default"] = "it"
    fig_w = fig_width_mm / 25.4
    fig_h = fig_w * H / float(W)
    fig = plt.figure(figsize=(fig_w, fig_h), dpi=dpi)
    ax = fig.add_axes([0, 0, 1, 1])
    ax.imshow(img, extent=[0, W, H, 0], interpolation="lanczos", zorder=1)
    ax.set_xlim(0, W); ax.set_ylim(H, 0); ax.axis("off")
    ann = build_annotations(meta, include_distance=include_distance)
    fig.savefig(out_pdf, format="pdf", bbox_inches=None, pad_inches=0)
    if out_png:
        fig.savefig(out_png, format="png", dpi=dpi, bbox_inches=None, pad_inches=0)
    plt.close(fig)
    return ann


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--input", default="raw_handover.png")
    ap.add_argument("--metadata", default="scene_metadata.json")
    ap.add_argument("--outdir", default=".")
    a = ap.parse_args()
    outdir = Path(a.outdir); outdir.mkdir(parents=True, exist_ok=True)
    meta = json.load(open(a.metadata))
    if Path(a.input).is_absolute():
        raw = Path(a.input)
    elif Path(a.input).exists():
        raw = Path(a.input)
    else:
        raw = outdir / a.input
    if not raw.exists():
        raise RuntimeError("raw image missing: %s" % raw)
    ann_a = render(meta, raw, outdir / "fig1a_en.pdf", outdir / "fig1a_en.png",
                   include_distance=False, fig_width_mm=85.0, dpi=600)
    ann_b = render(meta, raw, outdir / "fig1a_en_distance.pdf",
                   outdir / "fig1a_en_distance.png", include_distance=True,
                   fig_width_mm=85.0, dpi=600)
    # print preview at exact 85 mm column width (same vector figure, dedicated file)
    render(meta, raw, outdir / "fig1a_print_preview.pdf", None,
           include_distance=False, fig_width_mm=85.0, dpi=600)
    ann = {
        "generated_at": datetime.datetime.now().isoformat(timespec="seconds"),
        "source_raw": str(raw.resolve()), "source_raw_sha256": sha256(raw),
        "scenario_metadata": str(Path(a.metadata).resolve()),
        "selected_candidate": meta.get("selected_candidate"),
        "camera": meta["camera"],
        "versions": {
            "fig1a_en.pdf": {"distance_label": "$d_0$", "distance_value": None},
            "fig1a_en_distance.pdf": {"distance_label": "$d_0 = %.2f\\ \\mathrm{m}$" % ann_b["distance_d0_m"],
                                      "distance_value_m": ann_b["distance_d0_m"]},
            "fig1a_print_preview.pdf": {"width_mm": 85.0, "distance_label": "$d_0$"},
        },
        "annotations": ann_a["annotations"],
        "fonts": ann_a["fonts"],
        "font_sizes_pt": ann_a["font_sizes_pt"],
        "styles": ann_a["styles"],
        "paper_column_width_mm": 85.0,
        "vector_objects_note": "Text, leader lines, arrows, hollow circle, filled P and dashed lines are matplotlib vector patches/text; only the underlying raw screenshot is raster.",
        "outputs": ["fig1a_en.pdf", "fig1a_en.png", "fig1a_en_distance.pdf",
                    "fig1a_en_distance.png", "fig1a_print_preview.pdf"],
    }
    # annotation metadata for version B uses same geometry with d0 text variant
    ann["annotations_distance_variant"] = ann_b["annotations"]["d0"]
    with open(outdir / "annotation_metadata.json", "w") as fh:
        json.dump(ann, fh, indent=2, default=str)
    print("wrote annotations and figures in", outdir)


if __name__ == "__main__":
    main()
