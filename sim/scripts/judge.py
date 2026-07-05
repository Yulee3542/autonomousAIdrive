#!/usr/bin/env python3
"""Time-trial judge: laps the car against the rulebook on ground-truth poses.

Times CCW laps in the outer lane and scores the time-trial penalties
(RULES_SUMMARY.md):
  b3 침범   touch the center dashed line          +10 s (same dash once)
  b1 이탈   one wheel fully outside the lane      +15 s (per excursion)
  b2 진행불가 stopped >= 5 s                       +20 s

Pose source is Gazebo ground truth, streamed straight from
/world/track/dynamic_pose/info via `gz topic --json-output` -- NOT /av/odom
(drifts), and not the ros_gz bridge (its Pose_V->TFMessage conversion drops
the model names). Timing uses the sim-time stamps in the messages.

Usage (in container, with the sim + lane stack running):
  python3 judge.py [--laps 2] [--timeout 240] [--csv /tmp/judge_trace.csv]
Exit 0 = PASS (all laps done, 0 penalties, within timeout), 1 = FAIL.
"""
import argparse
import json
import math
import os
import subprocess
import sys
import time
from collections import deque

import numpy as np

POSE_TOPIC = "/world/track/dynamic_pose/info"
MODEL = "av_car"

# ---- track geometry: loaded from the same centreline gen_track.py emits, so
# the world, the judge and the controller can never drift apart ----
# NOTE (2026-07-05): LANE_W below is NOT actually auto-synced with
# gen_track.py's own LANE_W constant despite the comment above -- it's a
# separate hardcoded copy in this file. Caught stale after the ROAD_W fix
# (rules "850mm" is per-lane, not total -- LANE_W is now 0.85, not 0.425).
# Keep these two files' geometry constants in sync by hand until someone
# factors them into a shared module.
LANE_W = 0.85
MARK_W = 0.05
DASH_LEN = 0.30
GAP_LEN = 0.30
A_START = (0.0, -6.38)  # start/finish + lap timer anchor (bottom straight)

_HERE = os.path.dirname(os.path.abspath(__file__))
_CL_PATH = os.path.join(_HERE, "..", "track", "centerline.csv")
_CL = np.loadtxt(_CL_PATH, delimiter=",", comments="#")
_XY = _CL[:, :2]
_S = _CL[:, 2]
_PSI = _CL[:, 3]
S_LAP = float(_S[-1] + math.hypot(*(_XY[0] - _XY[-1])))
# dash pattern starts at centreline index 0 (matches gen_track's polyline_boxes)
_S_START_IDX = int(np.argmin(np.sum((_XY - np.array(A_START)) ** 2, axis=1)))
S_START = float(_S[_S_START_IDX])


def track_frame(x, y):
    """World (x,y) -> (s, d): arc length along the CCW centreline and the
    signed lateral offset (outward / toward the outer lane = +)."""
    i = int(np.argmin((_XY[:, 0] - x) ** 2 + (_XY[:, 1] - y) ** 2))
    psi = _PSI[i]
    nx, ny = math.sin(psi), -math.cos(psi)   # outward normal for a CCW loop
    d = (x - _XY[i, 0]) * nx + (y - _XY[i, 1]) * ny
    return _S[i], d

# ---- car geometry: must match sim/models/av_car/model.sdf ----
# 2026-07-05: was still the pre-measurement placeholder (wheelbase 0.35m,
# track 0.26m) -- updated to the real measured geometry from
# kinematic_single_track_parameters.md (wheelbase 0.545m, track 0.43m,
# tire width 50mm) that model.sdf has used since earlier today.
WHEELS = {"FL": (0.2725, 0.215), "FR": (0.2725, -0.215),
          "RL": (-0.2725, 0.215), "RR": (-0.2725, -0.215)}
WHEEL_HALF_W = 0.025  # half of the 0.05 m tire width (contact patch lateral extent)

# violation bands in d (signed offset from road centerline, outward +)
DASH_TOUCH = MARK_W / 2 + WHEEL_HALF_W          # |d| <= 0.045 -> on dashed band
OUT_OUTER = LANE_W + MARK_W / 2                  # d - half_w > 0.470 -> outside
DEBOUNCE_TICKS = 3                               # consecutive samples to confirm
DASH_PHASE_TOL = 0.03                            # m: tolerance at dash ends


def dash_at(s):
    """(on_dash, dash_id) for arc position s on the center dashed line."""
    period = DASH_LEN + GAP_LEN
    phase = s % period
    if phase < DASH_LEN + DASH_PHASE_TOL:      # on dash k (or just past its end)
        return True, int(s // period)
    if phase > period - DASH_PHASE_TOL:        # just before dash k+1
        return True, int(s // period) + 1
    return False, -1


class Judge:
    def __init__(self, laps, timeout, csv_path):
        self.laps = laps
        self.timeout = timeout
        self.csv = open(csv_path, "w") if csv_path else None
        if self.csv:
            self.csv.write("t,x,y,yaw,s,u," +
                           ",".join(f"d_{w}" for w in WHEELS) + "\n")

        self.t_first = None       # sim time of first sample
        self.prev_s = None
        self.u = None             # unwrapped arc progress, 0 at start line
        self.t_start = None       # sim time when the start line was crossed
        self.lap_times = []       # cumulative driving seconds at each lap line
        self.penalties = []       # (t_rel, code, secs, detail)
        self.done = False
        self.result = 1

        # violation state
        self.dash_hits = set()    # dash ids already penalized (b3 dedupe)
        self.b3_streak = {}       # wheel -> consecutive samples on a dash
        self.b1_streak = 0
        self.b1_active = False
        self.b1_clear_since = None
        self.b2_window = deque()  # (t, u) for stall detection
        self.b2_armed = True
        self.b2_progress_mark = 0.0
        self.b1_t0 = None         # start of the current b1 excursion
        self.b1_nagged = False
        self.n_samples = 0        # timed samples (for lane-occupancy stat)
        self.n_clean = 0          # ... with all four wheels cleanly in-lane

    def t_rel(self):
        return self.t_now - self.t_start if self.t_start is not None else 0.0

    def penalize(self, code, secs, detail):
        self.penalties.append((self.t_rel(), code, secs, detail))
        print(f"[{code} +{secs}s] t={self.t_rel():6.1f}  {detail}", flush=True)

    # ---- one ground-truth sample (sim time t, world pose x,y,yaw) ----
    def on_sample(self, t, x, y, yaw):
        self.t_now = t
        if self.t_first is None:
            self.t_first = t
        s, d = track_frame(x, y)

        # unwrapped lap progress (0 at the start line)
        if self.prev_s is None:
            s_rel0 = (s - S_START) % S_LAP
            self.u = s_rel0 - S_LAP if s_rel0 > S_LAP / 2 else s_rel0
            self.prev_u, self.prev_t = self.u, t
            print(f"judge: armed  s={s:.2f} d={d:+.3f} u={self.u:+.2f} "
                  f"(laps={self.laps}, timeout={self.timeout}s)", flush=True)
        else:
            ds = (s - self.prev_s + S_LAP / 2) % S_LAP - S_LAP / 2
            if ds < -0.5:
                print(f"judge: WARNING large backward step ds={ds:.2f}", flush=True)
            self.u += ds
        self.prev_s = s

        # timer start: first forward crossing of u = 0
        if self.t_start is None and self.prev_u <= 0.0 < self.u:
            frac = (0.0 - self.prev_u) / max(self.u - self.prev_u, 1e-9)
            self.t_start = self.prev_t + frac * (t - self.prev_t)
            print(f"judge: START  (sim t={self.t_start:.2f}s)", flush=True)

        # lap completion: u crosses k * S_LAP
        if self.t_start is not None:
            k = len(self.lap_times) + 1
            thresh = k * S_LAP
            if self.prev_u <= thresh < self.u:
                frac = (thresh - self.prev_u) / max(self.u - self.prev_u, 1e-9)
                t_cross = self.prev_t + frac * (t - self.prev_t)
                self.lap_times.append(t_cross - self.t_start)
                split = self.lap_times[-1] - (self.lap_times[-2] if k > 1 else 0.0)
                print(f"judge: LAP {k}  split={split:6.1f}s  "
                      f"total={self.lap_times[-1]:6.1f}s", flush=True)
                if k >= self.laps:
                    self.finish()
                    return

        # wheel positions in the track frame
        wheel_d = {}
        cy, sy = math.cos(yaw), math.sin(yaw)
        for name, (lx, ly) in WHEELS.items():
            wx, wy = x + lx * cy - ly * sy, y + lx * sy + ly * cy
            wheel_d[name] = track_frame(wx, wy)

        if self.t_start is not None:
            self.check_violations(t, wheel_d)

        if self.csv:
            self.csv.write(f"{t:.2f},{x:.3f},{y:.3f},{yaw:.3f},{s:.3f},"
                           f"{self.u:.3f}," +
                           ",".join(f"{wheel_d[w][1]:.3f}" for w in WHEELS) + "\n")

        self.prev_u, self.prev_t = self.u, t
        if t - self.t_first > self.timeout + 30:  # grace for reaching the start
            self.finish(timeout=True)

    def check_violations(self, t, wheel_d):
        # lane occupancy: all four wheels cleanly inside the outer lane
        self.n_samples += 1
        if all(DASH_TOUCH < wd <= OUT_OUTER for ws, wd in wheel_d.values()):
            self.n_clean += 1

        # b1: a wheel fully outside the lane (past dashed inward, or past outer solid)
        out = [w for w, (ws, wd) in wheel_d.items()
               if wd + WHEEL_HALF_W < -MARK_W / 2 or wd - WHEEL_HALF_W > OUT_OUTER]
        if out:
            self.b1_streak += 1
            self.b1_clear_since = None
            if not self.b1_active and self.b1_streak >= DEBOUNCE_TICKS:
                self.b1_active = True
                self.b1_t0, self.b1_nagged = t, False
                side = "inner" if wheel_d[out[0]][1] < 0 else "outer"
                self.penalize("b1", 15, f"이탈: wheel {out[0]} outside lane "
                              f"({side}), d={wheel_d[out[0]][1]:+.3f}")
            elif self.b1_active and not self.b1_nagged and t - self.b1_t0 > 3.0:
                self.b1_nagged = True
                print(f"judge: WARNING continuously out of lane since "
                      f"t={self.b1_t0 - self.t_start:.1f} -- wrong lane?", flush=True)
        else:
            self.b1_streak = 0
            if self.b1_active:
                if self.b1_clear_since is None:
                    self.b1_clear_since = t
                elif t - self.b1_clear_since > 0.5:
                    self.b1_active = False  # re-arm after 0.5 s fully back inside

        # b3: wheel patch on the center dashed line (suppressed during a b1 episode)
        if not self.b1_active:
            for w, (ws, wd) in wheel_d.items():
                if abs(wd) <= DASH_TOUCH:
                    on, did = dash_at(ws)
                    if on:
                        self.b3_streak[w] = self.b3_streak.get(w, 0) + 1
                        if self.b3_streak[w] >= DEBOUNCE_TICKS and did not in self.dash_hits:
                            self.dash_hits.add(did)
                            self.penalize("b3", 10, f"침범: wheel {w} on dash "
                                          f"#{did}, s={ws:.2f} d={wd:+.3f}")
                        continue
                self.b3_streak[w] = 0

        # b2: < 0.10 m forward progress over the trailing 5 s
        self.b2_window.append((t, self.u))
        while self.b2_window and t - self.b2_window[0][0] > 5.0:
            self.b2_window.popleft()
        if self.b2_armed:
            t_old, u_old = self.b2_window[0]
            if t - t_old >= 4.9 and self.u - u_old < 0.10:
                self.b2_armed = False
                self.b2_progress_mark = self.u
                self.penalize("b2", 20, f"진행불가: <0.10 m progress in 5 s "
                              f"(u={self.u:.2f})")
        elif self.u - self.b2_progress_mark > 0.3:
            self.b2_armed = True  # re-arm after fresh progress

    # ---- report ----
    def finish(self, timeout=False):
        self.done = True
        if self.csv:
            self.csv.close()
        drive = self.lap_times[-1] if len(self.lap_times) >= self.laps else None
        pen = sum(p[2] for p in self.penalties)
        print("\n== TIME TRIAL REPORT ==", flush=True)
        for i, lt in enumerate(self.lap_times):
            split = lt - (self.lap_times[i - 1] if i else 0.0)
            print(f"lap{i + 1}: {split:6.1f} s  (cumulative {lt:6.1f} s)")
        if timeout or drive is None:
            print(f"INCOMPLETE: {len(self.lap_times)}/{self.laps} laps, "
                  f"progress u={self.u if self.u is not None else 0.0:.1f} m "
                  f"of {self.laps * S_LAP:.1f} m")
        if self.penalties:
            print(f"penalties ({len(self.penalties)}):")
            for tr, code, secs, detail in self.penalties:
                print(f"  [{code} +{secs}s] t={tr:6.1f}  {detail}")
        else:
            print("penalties: none")
        if self.n_samples:
            occ = 100.0 * self.n_clean / self.n_samples
            print(f"in-lane occupancy: {occ:.1f}% of timed samples "
                  f"(all 4 wheels cleanly inside the outer lane)")
        if drive is not None:
            print(f"driving total: {drive:.1f} s   penalty: +{pen} s   "
                  f"final adjusted: {drive + pen:.1f} s   (limit {self.timeout} s)")
            ok = (not self.penalties) and drive <= self.timeout
            self.result = 0 if ok else 1
            print(f"RESULT: {'PASS' if ok else 'FAIL'}", flush=True)
        else:
            self.result = 1
            print("RESULT: FAIL (incomplete)", flush=True)


def yaw_of(q):
    x, y = q.get("x", 0.0), q.get("y", 0.0)
    z, w = q.get("z", 0.0), q.get("w", 1.0)
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--laps", type=int, default=2)
    ap.add_argument("--timeout", type=float, default=240.0)
    ap.add_argument("--csv", default=None)
    args = ap.parse_args()

    judge = Judge(args.laps, args.timeout, args.csv)
    proc = subprocess.Popen(
        ["gz", "topic", "-e", "--json-output", "-t", POSE_TOPIC],
        stdout=subprocess.PIPE, text=True, bufsize=1)
    warned = False
    t_wall0 = time.monotonic()
    try:
        for line in proc.stdout:
            if judge.done:
                break
            # wall safety net: generous so a slow headless RTF (software GL) can
            # still finish the laps; the real limit is sim time (on_sample).
            if time.monotonic() - t_wall0 > 4 * args.timeout + 120:
                judge.finish(timeout=True)
                break
            try:
                msg = json.loads(line)
            except json.JSONDecodeError:
                continue
            stamp = msg.get("header", {}).get("stamp", {})
            t = int(stamp.get("sec", 0)) + stamp.get("nsec", 0) * 1e-9
            car = next((p for p in msg.get("pose", [])
                        if p.get("name") == MODEL), None)
            if car is None:
                if not warned:
                    names = [p.get("name") for p in msg.get("pose", [])]
                    print(f"judge: no '{MODEL}' in {POSE_TOPIC}; "
                          f"models={names}", flush=True)
                    warned = True
                continue
            pos = car.get("position", {})
            judge.on_sample(t, pos.get("x", 0.0), pos.get("y", 0.0),
                            yaw_of(car.get("orientation", {})))
        else:
            print("judge: pose stream ended unexpectedly", flush=True)
    except KeyboardInterrupt:
        pass
    finally:
        proc.terminate()
    if not judge.done:
        judge.finish(timeout=True)
    sys.exit(judge.result)


if __name__ == "__main__":
    main()
