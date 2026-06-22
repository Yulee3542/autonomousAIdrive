#!/usr/bin/env python3
"""Offline kinematic tuner for the path_tracker time-trial controller.

Runs the SAME pure-pursuit law (rear-axle, curve-limited speed) as
av_perception/path_tracker.py against a kinematic bicycle model on the
reconstructed centreline, and scores it with the SAME lane bands as judge.py
(b3 dash touch |d|<=0.045, b1 outside d-0.02>0.45 / d+0.02<-0.025). Lets you
sweep lane_offset / look-ahead / speed in seconds instead of minutes of Gazebo.

It is OPTIMISTIC (no tyre slip or steering lag), so leave a margin: a config
that is clean here with d comfortably inside [0.045, 0.45] passes in Gazebo;
one that only just fits does not. This is how the shipped params were chosen
(v_max 0.55, lane_offset 0.245, ld_gain 1.1 -> 0 penalties, d=[0.071,0.424]).

Usage:
  python3 sim/scripts/tune_path_tracker.py [lane_offset] [ld_gain] [ld_min] [v_max]
"""
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
CL = os.path.join(HERE, "..", "track", "centerline.csv")

WB = 0.35
WHEELS = [(0.175, 0.13), (0.175, -0.13), (-0.175, 0.13), (-0.175, -0.13)]
HALF_W, DASH_TOUCH, OUT_OUTER = 0.02, 0.045, 0.45


def run(lane_offset=0.245, ld_gain=1.1, ld_min=0.65, v_max=0.55,
        ld_max=1.4, v_min=0.35, a_lat=1.8, a_long=1.0, preview=2.2):
    cl = np.loadtxt(CL, delimiter=",", comments="#")
    xy, s, psi, kappa = cl[:, :2], cl[:, 2], cl[:, 3], cl[:, 4]
    n = len(xy)
    total = s[-1] + math.hypot(*(xy[0] - xy[-1]))
    ds = total / n
    nrm = np.column_stack([np.sin(psi), -np.cos(psi)])
    ref = xy + lane_offset * nrm
    px, py = ref[:, 0], ref[:, 1]
    ak = np.abs(kappa)
    span = max(1, int(preview / ds))

    def frame(x, y):
        i = int(np.argmin((xy[:, 0] - x) ** 2 + (xy[:, 1] - y) ** 2))
        return s[i], (x - xy[i, 0]) * math.sin(psi[i]) - (y - xy[i, 1]) * math.cos(psi[i])

    i = int(np.argmin(xy[:, 0] ** 2 + (xy[:, 1] + 6.59) ** 2))
    x, y, yaw, v, dt = px[i], py[i], psi[i], 0.3, 0.02
    b3, b1, clean, tot, mn, mx, travel, prev = set(), 0, 0, 0, 9, -9, 0.0, None
    kmax_steer = math.tan(0.5) / WB
    for step in range(int(2.3 * total / 0.5 / dt)):
        rx, ry = x - 0.5 * WB * math.cos(yaw), y - 0.5 * WB * math.sin(yaw)
        i0 = int(np.argmin((px - rx) ** 2 + (py - ry) ** 2))
        kmx = ak[[(i0 + k) % n for k in range(span)]].max()
        vt = v_max if kmx < 1e-3 else max(v_min, min(v_max, math.sqrt(a_lat / kmx)))
        v = max(0.05, v + max(-a_long * dt, min(a_long * dt, vt - v)))
        ld = max(ld_min, min(ld_max, ld_gain * v))
        j = i0
        for _ in range(n):
            if (px[j] - rx) ** 2 + (py[j] - ry) ** 2 >= ld * ld:
                break
            j = (j + 1) % n
        al = math.atan2(math.sin(math.atan2(py[j] - ry, px[j] - rx) - yaw),
                        math.cos(math.atan2(py[j] - ry, px[j] - rx) - yaw))
        kap = max(-kmax_steer, min(kmax_steer,
                  2 * math.sin(al) / max(math.hypot(px[j] - rx, py[j] - ry), 1e-3)))
        x += v * math.cos(yaw) * dt
        y += v * math.sin(yaw) * dt
        yaw += v * kap * dt
        if prev is not None:
            travel += (s[i0] - s[prev] + total / 2) % total - total / 2
        prev = i0
        cy, sy, ok = math.cos(yaw), math.sin(yaw), True
        for lx, ly in WHEELS:
            ws, wd = frame(x + lx * cy - ly * sy, y + lx * sy + ly * cy)
            mn, mx = min(mn, wd), max(mx, wd)
            if wd + HALF_W < -0.025 or wd - HALF_W > OUT_OUTER:
                b1 += 1; ok = False
            if abs(wd) <= DASH_TOUCH:
                b3.add(int(ws // 0.6)); ok = False
        tot += 1; clean += ok
        if travel > 2.05 * total:
            break
    print(f"offset={lane_offset} ld_gain={ld_gain} ld_min={ld_min} v_max={v_max}"
          f" | b3={len(b3)} b1={b1} clean={100 * clean / tot:.0f}%"
          f" d=[{mn:.3f},{mx:.3f}] simT={step * dt:.0f}s (2 laps)")


if __name__ == "__main__":
    names = ("lane_offset", "ld_gain", "ld_min", "v_max")
    kw = {names[i]: float(v) for i, v in enumerate(sys.argv[1:])}
    run(**kw)
