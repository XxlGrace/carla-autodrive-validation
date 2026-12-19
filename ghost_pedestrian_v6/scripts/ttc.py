#!/usr/bin/env python3
"""2-D constant-velocity geometric collision TTC.

Ego: oriented rectangle (half-length hl along heading, half-width hw across).
Pedestrian: circle of radius r.
TTC = inf { s >= 0 : inflated rectangle (radius r) contains pedestrian centre }.
All geometry in the plane; velocities in m/s; time in seconds.
"""
import math

INF = float("inf")


def point_rect_distance(px, py, hl, hw):
    qx = max(abs(px) - hl, 0.0)
    qy = max(abs(py) - hw, 0.0)
    return math.hypot(qx, qy)


def ttc_rect_circle(dx, dy, vx, vy, hl, hw, r):
    """First continuous contact time for a circle vs an axis-aligned rect.

    dx, dy : circle centre relative to rect centre (rect frame)
    vx, vy : relative velocity of circle w.r.t. rect (rect frame)
    """
    if point_rect_distance(dx, dy, hl, hw) <= r + 1e-12:
        return 0.0
    v2 = vx * vx + vy * vy
    if v2 < 1e-14:
        return INF
    best = INF
    # four flat faces (offset by r)
    if vx < -1e-12:
        s = ((hl + r) - dx) / vx
        if s >= 0.0 and abs(dy + vy * s) <= hw + 1e-9:
            best = min(best, s)
    elif vx > 1e-12:
        s = (-(hl + r) - dx) / vx
        if s >= 0.0 and abs(dy + vy * s) <= hw + 1e-9:
            best = min(best, s)
    if vy < -1e-12:
        s = ((hw + r) - dy) / vy
        if s >= 0.0 and abs(dx + vx * s) <= hl + 1e-9:
            best = min(best, s)
    elif vy > 1e-12:
        s = (-(hw + r) - dy) / vy
        if s >= 0.0 and abs(dx + vx * s) <= hl + 1e-9:
            best = min(best, s)
    # four corner circles
    rr = r * r
    for sx in (-1.0, 1.0):
        for sy in (-1.0, 1.0):
            cx, cy = sx * hl, sy * hw
            ax, ay = dx - cx, dy - cy
            b = ax * vx + ay * vy
            c = ax * ax + ay * ay - rr
            disc = b * b - v2 * c
            if disc < 0.0:
                continue
            sq = math.sqrt(disc)
            s1 = (-b - sq) / v2
            s2 = (-b + sq) / v2
            for s in (s1, s2):
                if s < 0.0:
                    continue
                px = dx + vx * s
                py = dy + vy * s
                if (px - cx) * sx >= -1e-9 and (py - cy) * sy >= -1e-9:
                    best = min(best, s)
                    break
    return best if best < INF else INF


def ttc_ego_ped(ex, ey, ego_yaw, vx_e, vy_e, px, py, vx_p, vy_p,
                hl=2.45, hw=0.975, r=0.35):
    """TTC between ego oriented rectangle and pedestrian circle (world frame).

    ego_yaw is the heading of the ego longitudinal axis (radians, CCW, world x).
    """
    cs, sn = math.cos(ego_yaw), math.sin(ego_yaw)
    dx, dy = px - ex, py - ey
    dvx, dvy = vx_p - vx_e, vy_p - vy_e
    lx = dx * cs + dy * sn
    ly = -dx * sn + dy * cs
    lvx = dvx * cs + dvy * sn
    lvy = -dvx * sn + dvy * cs
    return ttc_rect_circle(lx, ly, lvx, lvy, hl, hw, r)


def clearance_ego_ped(ex, ey, ego_yaw, px, py, hl=2.45, hw=0.975, r=0.35):
    cs, sn = math.cos(ego_yaw), math.sin(ego_yaw)
    dx, dy = px - ex, py - ey
    lx = dx * cs + dy * sn
    ly = -dx * sn + dy * cs
    return point_rect_distance(lx, ly, hl, hw) - r
