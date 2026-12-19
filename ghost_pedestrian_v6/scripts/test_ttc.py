#!/usr/bin/env python3
"""Synthetic correctness tests for ttc.py (analytic and dense-sampling)."""
import math
import random
import sys

from ttc import ttc_ego_ped, ttc_rect_circle, clearance_ego_ped, INF

HL, HW, R = 2.45, 0.975, 0.35


def brute(dx, dy, vx, vy, hl=HL, hw=HW, r=R, dt=1e-4, tmax=60.0):
    if clearance_ego_ped(dx, dy, 0.0, vx, vy) >= 0 and False:
        pass
    from ttc import point_rect_distance
    if point_rect_distance(dx, dy, hl, hw) <= r:
        return 0.0
    n = int(tmax / dt)
    for i in range(1, n + 1):
        t = i * dt
        if point_rect_distance(dx + vx * t, dy + vy * t, hl, hw) <= r + 1e-12:
            # refine with bisection between t-dt and t
            a, b = t - dt, t
            for _ in range(50):
                m = 0.5 * (a + b)
                if point_rect_distance(dx + vx * m, dy + vy * m, hl, hw) <= r:
                    b = m
                else:
                    a = m
            return 0.5 * (a + b)
    return INF


def close(a, b, tol=2e-3):
    if math.isinf(a) and math.isinf(b):
        return True
    if math.isinf(a) or math.isinf(b):
        return False
    return abs(a - b) <= tol


def main():
    tests = []

    # 1. stationary ego, pedestrian walking straight into the side
    t = ttc_ego_ped(0, 0, 0.0, 0, 0, 0.0, 5.0, 0, -2.0)
    tests.append(("ped_side_stationary_ego", t, (5.0 - (HW + R)) / 2.0))
    # 2. rear-end same direction (face contact)
    t = ttc_ego_ped(0, 0, 0.0, 5.0, 0, 10.0, 0.0, 2.0, 0)
    tests.append(("rear_end", t, (10.0 - (HL + R)) / 3.0))
    # 3. head-on parallel
    t = ttc_ego_ped(0, 0, 0.0, 5.0, 0, 20.0, 0.0, -3.0, 0)
    tests.append(("head_on", t, (20.0 - (HL + R)) / 8.0))
    # 4. staggered pass (no contact)
    t = ttc_ego_ped(0, 0, 0.0, 10.0, 0, 20.0, 20.0, 0, -5.0)
    tests.append(("staggered_inf", t, INF))
    # 5. parallel same speed (no closing)
    t = ttc_ego_ped(0, 0, 0.0, 7.0, 0, 10.0, 3.0, 7.0, 0)
    tests.append(("parallel_same_speed", t, INF))
    # 6. grazing miss (lateral offset just outside)
    off = HW + R + 0.05
    t = ttc_ego_ped(0, 0, 0.0, 0, 0, 10.0, off, 0, 0)
    tests.append(("stationary_both_far", t, INF))
    t = ttc_ego_ped(0, 0, 0.0, 0, 0, 10.0, off, -2.0, 0)
    tests.append(("grazing_miss", t, INF))
    t = ttc_ego_ped(0, 0, 0.0, 0, 0, 10.0, HW + R + 1e-4, -2.0, 0)
    # tangent: should reach contact only if exactly tangent; with +1e-4 miss -> inf
    tests.append(("tangent_just_miss", t, INF))
    # 7. already overlapping
    t = ttc_ego_ped(0, 0, 0.0, 0, 0, 1.0, 0.0, 0, 0)
    tests.append(("already_overlap", t, 0.0))
    # 8. rotated ego heading (90 deg)
    t = ttc_ego_ped(0, 0, math.pi / 2, 0.0, 5.0, 0.5, 10.0, 0.0, -2.0)
    # ego moves +y, front at y=HL; ped at y=10 moving -y along x=0.5
    tests.append(("rotated_90", t, (10.0 - HL - R) / 7.0))
    # 9. corner contact (diagonal approach)
    dx0, dy0, vx0, vy0 = 12.0, 9.0, -2.0, -2.0
    t = ttc_rect_circle(dx0, dy0, vx0, vy0, HL, HW, R)
    tb = brute(dx0, dy0, vx0, vy0)
    tests.append(("corner_diag", t, tb))

    # 10. random cross-check against dense sampling (with many colliding cases)
    rnd = random.Random(12345)
    mism = 0
    n_inf = 0
    for k in range(150):
        ego_yaw = rnd.uniform(-math.pi, math.pi)
        ex, ey = rnd.uniform(-5, 5), rnd.uniform(-5, 5)
        es = rnd.choice([0.0, 1.0, 2.0, 4.0, 6.0, 8.0, 10.0])
        pa = rnd.uniform(-math.pi, math.pi)
        ps = rnd.choice([0.0, 0.5, 1.0, 1.5, 3.0])
        # place pedestrian ahead of ego in ego frame, often in the corridor
        lx = rnd.uniform(0.0, 35.0)
        ly = rnd.uniform(-4.0, 4.0)
        cs, sn = math.cos(ego_yaw), math.sin(ego_yaw)
        wx = lx * cs - ly * sn
        wy = lx * sn + ly * cs
        px, py = ex + wx, ey + wy
        if rnd.random() < 0.5:
            # aim pedestrian velocity roughly across / against the ego corridor
            pa = ego_yaw + rnd.choice([math.pi / 2, -math.pi / 2, math.pi]) + rnd.uniform(-0.4, 0.4)
        vx_e, vy_e = es * cs, es * sn
        vx_p, vy_p = ps * math.cos(pa), ps * math.sin(pa)
        t1 = ttc_ego_ped(ex, ey, ego_yaw, vx_e, vy_e, px, py, vx_p, vy_p)
        dx = (px - ex) * cs + (py - ey) * sn
        dy = -(px - ex) * sn + (py - ey) * cs
        dvx = (vx_p - vx_e) * cs + (vy_p - vy_e) * sn
        dvy = -(vx_p - vx_e) * sn + (vy_p - vy_e) * cs
        sp = math.hypot(dvx, dvy)
        if sp < 1e-9:
            t2 = 0.0 if (max(abs(dx) - HL, 0) ** 2 + max(abs(dy) - HW, 0) ** 2) <= R * R else INF
        else:
            t2 = brute(dx, dy, dvx, dvy, dt=min(5e-3, 1e-3 / max(1.0, sp)),
                       tmax=min(120.0, (math.hypot(dx, dy) + 10) / max(sp, 0.1) + 2))
        n_inf += math.isinf(t2)
        if not close(t1, t2, tol=2e-2):
            mism += 1
            if mism <= 5:
                print("RAND MISMATCH", k, "ttc", t1, "brute", t2, "sp", sp)

    # 11. constructed near-contact cases (guaranteed finite for many)
    mism2 = 0
    nfin = 0
    for k in range(80):
        ego_yaw = rnd.uniform(-math.pi, math.pi)
        ex, ey = rnd.uniform(-5, 5), rnd.uniform(-5, 5)
        es = rnd.choice([2.0, 4.0, 6.0, 8.0, 10.0])
        ps = rnd.choice([0.5, 1.0, 1.5, 3.0])
        cs, sn = math.cos(ego_yaw), math.sin(ego_yaw)
        vx_e, vy_e = es * cs, es * sn
        # pedestrian crossing from one side at perpendicular heading
        side = rnd.choice([1.0, -1.0])
        pa = ego_yaw + side * math.pi / 2 + rnd.uniform(-0.25, 0.25)
        vx_p, vy_p = ps * math.cos(pa), ps * math.sin(pa)
        s_c = rnd.uniform(0.5, 6.0)
        # contact target in ego frame at time s_c
        mode = rnd.random()
        if mode < 0.5:
            tx = rnd.uniform(-1.0, 1.0)
            ty = side * (HW + R + rnd.uniform(-0.15, 0.15))
        else:
            tx = HL + R + rnd.uniform(-0.15, 0.15)
            ty = rnd.uniform(-0.7, 0.7)
        # world target position of ped centre at s_c, and ego centre at s_c
        ex_c = ex + vx_e * s_c
        ey_c = ey + vy_e * s_c
        wtx = ex_c + tx * cs - ty * sn
        wty = ey_c + tx * sn + ty * cs
        px = wtx - vx_p * s_c
        py = wty - vy_p * s_c
        t1 = ttc_ego_ped(ex, ey, ego_yaw, vx_e, vy_e, px, py, vx_p, vy_p)
        dx = (px - ex) * cs + (py - ey) * sn
        dy = -(px - ex) * sn + (py - ey) * cs
        dvx = (vx_p - vx_e) * cs + (vy_p - vy_e) * sn
        dvy = -(vx_p - vx_e) * sn + (vy_p - vy_e) * cs
        sp = math.hypot(dvx, dvy)
        t2 = brute(dx, dy, dvx, dvy, dt=min(5e-3, 1e-3 / max(1.0, sp)),
                   tmax=min(120.0, (math.hypot(dx, dy) + 10) / max(sp, 0.1) + 2))
        if not math.isinf(t2):
            nfin += 1
        if not close(t1, t2, tol=2e-2):
            mism2 += 1
            if mism2 <= 5:
                print("CONSTRUCTED MISMATCH", k, t1, t2)
    print("constructed cross-check: %d mismatches / 80, finite %d" % (mism2, nfin))
    mism += mism2
    ok = True
    for name, got, exp in tests:
        good = close(got, exp, tol=1e-3)
        ok = ok and good
        print("%-28s got %-12s exp %-12s %s" % (name, ("%.4f" % got) if not math.isinf(got) else "inf",
                                                 ("%.4f" % exp) if not math.isinf(exp) else "inf",
                                                 "OK" if good else "FAIL"))
    print("random cross-check: %d mismatches / 150 (inf cases %d); mism=%d" % (mism, n_inf, mism))
    print("ALL_OK" if (ok and mism == 0) else "SOME_FAILED")


if __name__ == "__main__":
    main()
