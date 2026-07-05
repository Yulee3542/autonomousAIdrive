#!/usr/bin/env python3
"""Generate the Gazebo (SDF) track world for the 2026 AI 자율주행 경진대회 twin.

Unlike the earlier stadium approximation, the centerline here is the REAL
rulebook track: a "guitar"/peanut loop reconstructed from the official CAD
(rules ver 2.4, p.8) by tracing the dashed center-line of the drawing. The
coarse trace lives in sim/track/centerline_cad.csv (metres, CCW, track-centred);
sim/track/extract_centerline.py documents how it was lifted off the raster.

This script fits a periodic spline through that trace, samples it uniformly,
and emits:
  - sim/worlds/track.sdf      the painted track + traffic-light gantry
  - sim/track/centerline.csv  dense x,y,s,psi,kappa  (consumed by judge.py and
                              the path_tracker controller -- single source of
                              geometric truth, so the three never drift apart)

Rule dimensions (ver 2.4 §4.1):
  road width 850 mm -> two 425 mm lanes | marking 50 mm | start line 100 mm
  crosswalk 1000x100 mm | parking slot 950x1500 mm
Lane layout (§2.1/§4.3): inner solid = lane-1 IN, centre dashed = boundary,
outer solid = lane-2 OUT. Time-trial driving is CCW on the OUTER lane.

Mission layout follows the CAD (§4.2/4.6/4.7/4.8): the start/lap line is on the
bottom straight (OUTER lane), the obstacle section is the right side, and the
crosswalk + traffic light + parking entrance sit on the opposite (top) straight.
Refine STRAIGHT/feature anchors against the surveyed track at the 8/3 practice.
"""
import math
import os

import numpy as np
from scipy.interpolate import splprep, splev

# ---- track geometry (metres) ----
# 2026-07-05: rules p.7 "도로 폭: 850mm" turned out to mean per-LANE width, not
# total road width -- confirmed by measuring the CAD drawing directly (road
# width came out ~1.8m at multiple straight cross-sections, using a scale
# verified against the drawing's own labeled 11118.84x14500mm envelope, not
# ~0.85m). Total road width is therefore 2x850mm.
ROAD_W = 1.70           # total road width (2 lanes @ 850mm each)
LANE_W = ROAD_W / 2     # one lane (0.85)
HALF_LANE = LANE_W / 2  # offset of a lane centre from the road centreline
MARK_W = 0.05           # lane marking width
START_W = 0.10          # start line width
DASH_LEN = 0.30         # dashed line: dash length
GAP_LEN = 0.30          # dashed line: gap length
N_DENSE = 1900          # uniform centreline samples (~2 cm at 38 m perimeter)

HERE = os.path.dirname(os.path.abspath(__file__))
CAD = os.path.join(HERE, "..", "track", "centerline_cad.csv")
OUT = os.path.join(HERE, "..", "worlds", "track.sdf")
CL_OUT = os.path.join(HERE, "..", "track", "centerline.csv")


# ===================================================================
#  centreline
# ===================================================================
def load_dense_centerline():
    """Spline-fit the CAD trace and resample to uniform arc length.

    Returns (cl, s, psi, kappa, total) where cl is (N,2) metres, s is the
    cumulative arc length, psi the tangent heading, kappa the signed curvature.
    """
    pts = np.loadtxt(CAD, delimiter=",", comments="#")
    # close + de-duplicate so splprep(per=1) is happy
    if np.hypot(*(pts[0] - pts[-1])) < 1e-6:
        pts = pts[:-1]
    tck, _ = splprep([pts[:, 0], pts[:, 1]], s=0.0, per=1, k=3)
    u = np.linspace(0.0, 1.0, 8000, endpoint=False)
    x, y = splev(u, tck)
    seg = np.hypot(np.diff(x, append=x[0]), np.diff(y, append=y[0]))
    s_fine = np.concatenate([[0.0], np.cumsum(seg)])[:-1]
    total = s_fine[-1] + seg[-1]
    su = np.linspace(0.0, total, N_DENSE, endpoint=False)
    cx = np.interp(su, s_fine, x, period=total)
    cy = np.interp(su, s_fine, y, period=total)
    cl = np.column_stack([cx, cy])
    # ensure CCW (outward normal = (ty,-tx) only points outward for CCW loops)
    area = np.sum(cl[:, 0] * np.roll(cl[:, 1], -1) - np.roll(cl[:, 0], -1) * cl[:, 1])
    if area < 0:
        cl = cl[::-1]
        su = su[::-1] * -1 % total  # keep s increasing in travel direction
        order = np.argsort(su)
        cl, su = cl[order], su[order]
    dx = np.gradient(cl[:, 0]); dy = np.gradient(cl[:, 1])
    psi = np.arctan2(dy, dx)
    ddx = np.gradient(dx); ddy = np.gradient(dy)
    kappa = (dx * ddy - dy * ddx) / np.maximum((dx * dx + dy * dy) ** 1.5, 1e-9)
    return cl, su, psi, kappa, total


def tangents(cl):
    t = np.zeros_like(cl)
    t[1:-1] = cl[2:] - cl[:-2]
    t[0] = cl[1] - cl[-1]
    t[-1] = cl[0] - cl[-2]
    t /= np.maximum(np.hypot(t[:, 0], t[:, 1]), 1e-9)[:, None]
    return t


def offset_loop(cl, t, d):
    """Offset the closed centreline by signed distance d (outward = +)."""
    nrm = np.column_stack([t[:, 1], -t[:, 0]])  # outward normal for a CCW loop
    return cl + d * nrm


# ===================================================================
#  SDF visual helpers
# ===================================================================
def box_visual(name, cx, cy, yaw, length, width, color="1 1 1 1", z=0.011):
    return f"""
      <visual name="{name}">
        <pose>{cx:.4f} {cy:.4f} {z:.4f} 0 0 {yaw:.5f}</pose>
        <geometry><box><size>{length:.4f} {width:.4f} 0.002</size></box></geometry>
        <material><ambient>{color}</ambient><diffuse>{color}</diffuse></material>
      </visual>"""


def polyline_boxes(pts, name, width, color="1 1 1 1", dashed=False, z=0.011):
    """Emit short boxes connecting consecutive points of a closed polyline."""
    vis = []
    n = len(pts)
    arc = 0.0
    for i in range(n):
        x0, y0 = pts[i]
        x1, y1 = pts[(i + 1) % n]
        dx, dy = x1 - x0, y1 - y0
        seg = math.hypot(dx, dy)
        if seg < 1e-6:
            continue
        if dashed:
            phase = arc % (DASH_LEN + GAP_LEN)
            arc += seg
            if phase > DASH_LEN:
                continue
        yaw = math.atan2(dy, dx)
        vis.append(box_visual(f"{name}_{i}", (x0 + x1) / 2, (y0 + y1) / 2, yaw,
                              seg * 1.02, width, color=color, z=z))
    return "".join(vis)


# ===================================================================
#  feature placement (find the centreline frame nearest a world anchor)
# ===================================================================
def frame_at(cl, t, anchor):
    """Return (point, yaw, normal) of the centreline sample nearest anchor."""
    i = int(np.argmin(np.sum((cl - np.asarray(anchor, float)) ** 2, axis=1)))
    p = cl[i]
    yaw = math.atan2(t[i, 1], t[i, 0])
    nrm = np.array([t[i, 1], -t[i, 0]])  # outward
    return p, yaw, nrm, i


def cross_road_line(cl, t, anchor, width_along, color, lane="full", z=0.012,
                    name="line"):
    """A line painted across the road at `anchor`, `width_along` m along travel.

    lane: 'full' spans both lanes; 'outer' only the outer (time-trial) lane.
    """
    p, yaw, nrm, _ = frame_at(cl, t, anchor)
    if lane == "outer":
        c = p + nrm * HALF_LANE
        span = LANE_W
    else:
        c = p
        span = ROAD_W
    # box length runs across the road (perpendicular to travel) -> yaw+90
    return box_visual(name, c[0], c[1], yaw + math.pi / 2, span, width_along,
                      color=color, z=z)


# ===================================================================
#  builders
# ===================================================================
def build_lines(cl, t):
    vis = []
    vis.append(polyline_boxes(offset_loop(cl, t, -LANE_W), "in_solid", MARK_W))
    vis.append(polyline_boxes(offset_loop(cl, t, 0.0), "center_dash", MARK_W, dashed=True))
    vis.append(polyline_boxes(offset_loop(cl, t, +LANE_W), "out_solid", MARK_W))
    return "".join(vis)


# world anchors lifted from the CAD (metres, track-centred)
A_START = (0.0, -6.38)     # start/finish + lap timer, bottom straight
A_CROSS = (-0.85, 6.55)    # crosswalk centre, top straight
# 2026-07-05: A_TLIGHT/A_END were only ~1.46m / ~1.02m of arc length from
# A_CROSS -- too tight for a ~1.0m-long car to stop, wait, and pull away
# again (flagged as looking wrong in the running sim). No exact rulebook
# distance is given for this, so these are widened to a reasoned ~2.5m stop
# clearance and ~2.0m runout past the crosswalk (picked by walking that far
# along centerline.csv's arc length from A_CROSS) rather than a precise CAD
# trace -- refine at the 8/3 practice like the rest of the anchors.
# TODO (2026-07-05, unresolved): the ~2.5m gap above from A_TLIGHT to the
# crosswalk (A_CROSS) is a reasoned guess, NOT read off the CAD -- no rule
# text gives an exact distance here, and no CAD witness line for it was found
# (the "IN"/measurements near the traffic light turned out to be the parking
# mission's 3cm start-position marker, not this gap). Flagged as looking too
# close in the running sim; needs a real reference (rulebook diagram detail,
# team member who's seen the real track, or the 8/3 practice) to correct.
A_TLIGHT = (1.6333, 6.4757)   # traffic light + stop line, ~2.5m before the crosswalk
A_END = (-2.7392, 5.9453)     # mission end line, ~2.0m past the crosswalk

# TODO (2026-07-05, unresolved): PARK_ZONES below sits ~2.7m from the nearest
# actual road edge at this y-range (checked against centerline.csv -- the
# island here is a surprisingly wide ~6.7m, and (-0.6, y) is stranded in the
# middle of it, not adjacent to either road strip). The CAD's real parking
# slots ("1500"/"950" labels) are inside the LEFT tail-loop, not this central
# waist area -- these coordinates look like an early approximation that was
# never corrected against the CAD. Not fixing now: each mission (time-trial,
# obstacle, traffic-light, parking) gets its own independent start/reset (see
# lap_watch.sh's set_pose calls), so the parking zone doesn't need to be
# drivable-to from the main lap for dev/testing purposes -- but its position
# should still eventually be re-traced from the CAD for visual/physical
# accuracy. Re-trace properly (see sim/track/extract_centerline.py's method)
# or confirm against the real track at the 8/3 practice before trusting this
# for anything beyond rough dev testing.
PARK_ZONES = [(-0.6, 2.8), (-0.6, 0.6)]  # central-island zone centres (world m)


def build_start_line(cl, t):
    return cross_road_line(cl, t, A_START, START_W, "0.1 0.9 0.1 1",
                           lane="full", name="start_line")


def build_crosswalk(cl, t):
    """Zebra crosswalk on the top straight: stripes run ALONG travel and are
    spread ACROSS the road (§4.1: 1000x100 mm zone -- depth=1.0m along travel,
    each stripe 100mm wide; previously 0.50/0.08 didn't match the rule text,
    fixed 2026-07-05 alongside the ROAD_W per-lane-width correction)."""
    p, yaw, nrm, _ = frame_at(cl, t, A_CROSS)
    vis = []
    n_stripes = 5
    depth, stripe_w = 1.00, 0.10
    for k in range(n_stripes):
        off = (k - (n_stripes - 1) / 2) * (ROAD_W / n_stripes)
        c = p + nrm * off
        vis.append(box_visual(f"crosswalk_{k}", c[0], c[1], yaw,
                              depth, stripe_w, z=0.012))
    return "".join(vis)


def build_mission_lines(cl, t):
    """Stop line before the crosswalk + mission end line just past it (§4.7)."""
    p, yaw, nrm, _ = frame_at(cl, t, A_TLIGHT)
    stop = cross_road_line(cl, t, A_TLIGHT, 0.10, "0.9 0.9 0.1 1",
                           lane="full", name="stop_line")
    end = cross_road_line(cl, t, A_END, MARK_W, "0.2 0.6 1.0 1",
                          lane="full", name="end_line")
    return stop + end


def build_parking(cl, t):
    """Two vertical-parking zones in the central island (§4.8: pick one on the
    day; 3 slots per zone so the car reverses BETWEEN two parked cars). Slots
    run in +y (open toward the top straight); 3 slots side by side in x. Gray
    apron marks the staging area. Axis-aligned to the (near-horizontal) top
    straight -- refine to the surveyed island layout at the 8/3 practice."""
    slot_w, slot_l = 0.95, 1.50
    vis = []
    for zi, (ox, oy) in enumerate(PARK_ZONES):
        vis.append(box_visual(f"park{zi}_apron", ox, oy, 0.0,
                              slot_w * 3 + 0.3, slot_l + 0.3,
                              color="0.45 0.45 0.45 1", z=0.0105))
        for j in range(4):  # 4 dividers -> 3 slots
            x = ox + (j - 1.5) * slot_w
            vis.append(box_visual(f"park{zi}_div{j}", x, oy, math.pi / 2,
                                  slot_l, MARK_W))
        vis.append(box_visual(f"park{zi}_back", ox, oy - slot_l / 2, 0.0,
                              slot_w * 3, MARK_W))
    return "".join(vis)


# ---- traffic light (gantry over the outer lane at the crosswalk) ----
TL_Z = 0.62             # lamp height
TL_DLAMP = 0.11         # lamp spacing
TL_LAMP_OFF_Z = -1.0    # parked underground = off


def _tl_frame(cl, t):
    p, yaw, nrm, _ = frame_at(cl, t, A_TLIGHT)
    over = p + nrm * HALF_LANE          # centre of the outer lane
    return p, yaw, nrm, over


def build_traffic_light(cl, t):
    """Gantry over the outer lane facing the approaching car, plus three movable
    lamp glow models raised into the housing by sim/scripts/tl_set.sh (§4.7)."""
    p, yaw, nrm, over = _tl_frame(cl, t)
    fwd = np.array([math.cos(yaw), math.sin(yaw)])   # travel direction
    side = nrm                                        # outward (toward pole)
    pole = over + side * (LANE_W + 0.45)
    # lamp lateral positions: spaced across travel so the driver sees R|Y|G
    lamp_xy = {c: over + fwd * (TL_DLAMP * o)
               for c, o in (("red", 1), ("yellow", 0), ("green", -1))}
    lenses = ""
    for color in ("red", "yellow", "green"):
        lx, ly = lamp_xy[color]
        lenses += f"""
        <visual name="lens_{color}">
          <pose>{lx:.4f} {ly:.4f} {TL_Z:.3f} 0 1.5708 {yaw:.5f}</pose>
          <geometry><cylinder><radius>0.045</radius><length>0.006</length></cylinder></geometry>
          <material><ambient>0.03 0.03 0.03 1</ambient><diffuse>0.03 0.03 0.03 1</diffuse></material>
        </visual>"""
    arm_mid = (over + pole) / 2
    arm_len = float(np.hypot(*(pole - over))) + 0.1
    gantry = f"""
    <model name="traffic_light">
      <static>true</static>
      <link name="structure">
        <visual name="pole">
          <pose>{pole[0]:.4f} {pole[1]:.4f} 0.37 0 0 0</pose>
          <geometry><cylinder><radius>0.025</radius><length>0.74</length></cylinder></geometry>
          <material><ambient>0.2 0.2 0.2 1</ambient><diffuse>0.2 0.2 0.2 1</diffuse></material>
        </visual>
        <visual name="arm">
          <pose>{arm_mid[0]:.4f} {arm_mid[1]:.4f} 0.715 0 0 {yaw + math.pi/2:.5f}</pose>
          <geometry><box><size>0.04 {arm_len:.3f} 0.04</size></box></geometry>
          <material><ambient>0.2 0.2 0.2 1</ambient><diffuse>0.2 0.2 0.2 1</diffuse></material>
        </visual>
        <visual name="housing">
          <pose>{over[0]:.4f} {over[1]:.4f} {TL_Z:.3f} 0 0 {yaw:.5f}</pose>
          <geometry><box><size>0.06 0.36 0.14</size></box></geometry>
          <material><ambient>0.1 0.1 0.1 1</ambient><diffuse>0.1 0.1 0.1 1</diffuse></material>
        </visual>{lenses}
        <collision name="pole_col">
          <pose>{pole[0]:.4f} {pole[1]:.4f} 0.37 0 0 0</pose>
          <geometry><cylinder><radius>0.025</radius><length>0.74</length></cylinder></geometry>
        </collision>
      </link>
    </model>"""
    lamps = "".join(_lamp_model(c, rgba, lamp_xy[c])
                    for c, rgba in (("red", "1 0.05 0.05 1"),
                                    ("yellow", "1 0.9 0.1 1"),
                                    ("green", "0.1 1 0.2 1")))
    return gantry + lamps


def _lamp_model(color, rgba, xy):
    """A movable glow disk = one lamp ON. Spawned underground (off); tl_set.sh
    raises one to TL_Z via /world/track/set_pose."""
    return f"""
    <model name="tl_{color}">
      <static>true</static>
      <pose>{xy[0]:.4f} {xy[1]:.4f} {TL_LAMP_OFF_Z:.2f} 0 0 0</pose>
      <link name="lamp">
        <pose>0 0 0 0 1.5708 0</pose>
        <visual name="glow">
          <geometry><cylinder><radius>0.042</radius><length>0.012</length></cylinder></geometry>
          <material><ambient>{rgba}</ambient><diffuse>{rgba}</diffuse>
            <emissive>{rgba}</emissive></material>
        </visual>
      </link>
    </model>"""


# ===================================================================
#  centreline export (for judge.py + path_tracker)
# ===================================================================
def export_centerline(cl, s, psi, kappa, total):
    with open(os.path.abspath(CL_OUT), "w") as f:
        f.write(f"# x,y,s,psi,kappa  perimeter={total:.4f} m, "
                f"N={len(cl)}, CCW, track-centred (generated by gen_track.py)\n")
        for (x, y), si, pi, ki in zip(cl, s, psi, kappa):
            f.write(f"{x:.4f},{y:.4f},{si:.4f},{pi:.5f},{ki:.4f}\n")


# ===================================================================
def world():
    cl, s, psi, kappa, total = load_dense_centerline()
    t = tangents(cl)
    export_centerline(cl, s, psi, kappa, total)
    body = (build_lines(cl, t) + build_start_line(cl, t) + build_crosswalk(cl, t)
            + build_mission_lines(cl, t) + build_parking(cl, t))
    tl = build_traffic_light(cl, t)
    return f"""<?xml version="1.0" ?>
<!-- AUTO-GENERATED by sim/scripts/gen_track.py — edit the script, not this file.
     Centreline reconstructed from the rulebook CAD; see sim/track/. -->
<sdf version="1.10">
  <world name="track">
    <physics name="1ms" type="ignored">
      <max_step_size>0.002</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>

    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-contact-system" name="gz::sim::systems::Contact"/>
    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>

    <light type="directional" name="sun">
      <cast_shadows>false</cast_shadows>
      <pose>0 0 10 0 0 0</pose>
      <diffuse>1 1 1 1</diffuse>
      <specular>0.2 0.2 0.2 1</specular>
      <direction>-0.3 0.2 -1</direction>
    </light>

    <scene>
      <ambient>0.6 0.6 0.6 1</ambient>
      <background>0.7 0.8 0.9 1</background>
    </scene>

    <!-- asphalt ground + all painted markings live in one static model -->
    <model name="track_surface">
      <static>true</static>
      <link name="surface">
        <collision name="ground_col">
          <geometry><plane><normal>0 0 1</normal><size>40 40</size></plane></geometry>
          <surface><friction><ode><mu>1.0</mu><mu2>1.0</mu2></ode></friction></surface>
        </collision>
        <visual name="ground_vis">
          <geometry><plane><normal>0 0 1</normal><size>40 40</size></plane></geometry>
          <material><ambient>0.25 0.25 0.25 1</ambient><diffuse>0.25 0.25 0.25 1</diffuse></material>
        </visual>
        {body}
      </link>
    </model>
    {tl}
  </world>
</sdf>
"""


if __name__ == "__main__":
    os.makedirs(os.path.dirname(OUT), exist_ok=True)
    w = world()
    with open(os.path.abspath(OUT), "w") as f:
        f.write(w)
    print(f"wrote {os.path.abspath(OUT)}")
    print(f"wrote {os.path.abspath(CL_OUT)}")
