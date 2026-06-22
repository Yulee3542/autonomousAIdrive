#!/usr/bin/env python3
"""Pure-pursuit path tracker for the time-trial (the 'spline planner' the lane
follower's docstring asks for).

The earlier camera PI follower settles ~0.1 m outside the lane centre on curves
and cannot keep the OUTER lane clean on the reconstructed guitar track (tight
R~1.5 m waist) -- it accrues b3 침범 / b1 이탈 penalties. This node instead
tracks a geometric reference path: the rulebook centreline (sim/track/
centerline.csv, the same file judge.py scores against) offset into the OUTER
(time-trial) lane. It uses /av/odom for pose and the Ackermann plugin's (v, ω)
Twist interface, with look-ahead and curvature-limited speed so it stays mid
outer-lane and never clips the dashed centre or the outer solid.

This is the twin's reference/baseline controller -- it validates the track and
sets the clean lap time. The camera stack (lane_detector + lane_follow) remains
for developing the on-car perception pipeline.
"""
import json
import math
import os
import subprocess
import threading

import numpy as np
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry


class PathTracker(Node):
    def __init__(self):
        super().__init__("path_tracker")
        repo = os.environ.get("AV_REPO", "/workspace")
        self.declare_parameter("centerline_csv",
                               os.path.join(repo, "sim", "track", "centerline.csv"))
        self.declare_parameter("lane_offset", 0.22)   # +outward = outer-lane centre
        self.declare_parameter("v_max", 1.0)          # straight-line speed (m/s)
        self.declare_parameter("v_min", 0.35)         # tightest-curve speed
        self.declare_parameter("a_lat", 1.8)          # lateral accel budget (m/s^2)
        self.declare_parameter("a_long", 1.2)         # accel/brake ramp (m/s^2)
        self.declare_parameter("ld_gain", 1.1)        # look-ahead = ld_gain*v
        self.declare_parameter("ld_min", 0.55)
        self.declare_parameter("ld_max", 1.8)
        self.declare_parameter("wheel_base", 0.35)
        self.declare_parameter("max_steer", 0.5)      # plugin steering_limit (rad)
        self.declare_parameter("speed_preview", 2.2)  # m of path scanned for curvature
        self.declare_parameter("laps", 0)             # 0 = drive until stopped
        # pose source: 'ground_truth' = world-frame gz pose stream (correct for a
        # world-frame reference path); 'odom' = /av/odom anchored to the first
        # ground-truth sample (realistic but drifts). /av/odom alone is in the
        # odom frame (origin at spawn), which does NOT match the world path.
        self.declare_parameter("pose_source", "ground_truth")
        self.declare_parameter("gt_topic", "/world/track/dynamic_pose/info")
        self.declare_parameter("model", "av_car")
        # corner-cut compensation: shift the reference outward on curves by the
        # expected pure-pursuit cut (~Ld^2*kappa/8) so the car's actual centre
        # returns to the lane centre. Signed by curvature -> works for the CCW
        # curves and the reverse-curved waist alike.
        self.declare_parameter("cut_gain", 1.0)

        self.lane_offset = float(self.get_parameter("lane_offset").value)
        self.v_max = float(self.get_parameter("v_max").value)
        self.v_min = float(self.get_parameter("v_min").value)
        self.a_lat = float(self.get_parameter("a_lat").value)
        self.a_long = float(self.get_parameter("a_long").value)
        self.ld_gain = float(self.get_parameter("ld_gain").value)
        self.ld_min = float(self.get_parameter("ld_min").value)
        self.ld_max = float(self.get_parameter("ld_max").value)
        self.wb = float(self.get_parameter("wheel_base").value)
        self.max_kappa = math.tan(float(self.get_parameter("max_steer").value)) / self.wb
        self.preview = float(self.get_parameter("speed_preview").value)
        self.laps = int(self.get_parameter("laps").value)

        self._load_path(self.get_parameter("centerline_csv").value)

        self.x = self.y = self.yaw = None
        self.v_cmd = 0.0
        self.have_pose = False
        self.lap_progress = 0.0
        self.prev_s = None
        self.done = False

        self.pose_source = self.get_parameter("pose_source").value
        self.model = self.get_parameter("model").value
        self._gt = None                      # latest (x,y,yaw) from the gz stream
        self._anchor = None                  # odom->world transform (odom mode)
        self._gt_lock = threading.Lock()
        # ground-truth pose stream (world frame) -- the same source judge.py uses
        self._gt_thread = threading.Thread(target=self._gt_loop, daemon=True)
        self._gt_thread.start()
        if self.pose_source == "odom":
            self.create_subscription(Odometry, "/av/odom", self._odom, 10)
        self.pub = self.create_publisher(Twist, "/av/cmd_vel", 10)
        self.dt = 0.02
        self.timer = self.create_timer(self.dt, self.tick)  # 50 Hz
        self.get_logger().info(
            f"path_tracker: {len(self.px)} ref pts, perimeter {self.total:.1f} m, "
            f"lane_offset {self.lane_offset:+.2f} m, v {self.v_min}-{self.v_max} m/s")

    # ---- reference path ----
    def _load_path(self, path):
        cl = np.loadtxt(path, delimiter=",", comments="#")
        xy, s, psi, kappa = cl[:, :2], cl[:, 2], cl[:, 3], cl[:, 4]
        nrm = np.column_stack([np.sin(psi), -np.cos(psi)])  # outward (CCW loop)
        # outward offset = lane centre + curvature cut-compensation
        cut_gain = float(self.get_parameter("cut_gain").value)
        ld_nom = self.ld_gain * self.v_max
        comp = np.clip(cut_gain * ld_nom * ld_nom * kappa / 8.0, -0.12, 0.12)
        off = self.lane_offset + comp
        ref = xy + off[:, None] * nrm
        self.px, self.py = ref[:, 0], ref[:, 1]
        self.psi = psi
        self.kappa = np.abs(kappa)
        self.s = s
        self.total = float(s[-1] + math.hypot(self.px[0] - self.px[-1],
                                              self.py[0] - self.py[-1]))
        # mean spacing for preview-index math
        self.ds = self.total / len(self.px)

    @staticmethod
    def _yaw_of(q):
        x, y = q.get("x", 0.0), q.get("y", 0.0)
        z, w = q.get("z", 0.0), q.get("w", 1.0)
        return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))

    def _gt_loop(self):
        """Stream world-frame ground-truth poses from gz (like judge.py)."""
        topic = self.get_parameter("gt_topic").value
        proc = subprocess.Popen(
            ["gz", "topic", "-e", "--json-output", "-t", topic],
            stdout=subprocess.PIPE, text=True, bufsize=1)
        for line in proc.stdout:
            try:
                msg = json.loads(line)
            except json.JSONDecodeError:
                continue
            car = next((p for p in msg.get("pose", [])
                        if p.get("name") == self.model), None)
            if car is None:
                continue
            pos = car.get("position", {})
            yaw = self._yaw_of(car.get("orientation", {}))
            with self._gt_lock:
                self._gt = (pos.get("x", 0.0), pos.get("y", 0.0), yaw)

    def _odom(self, m):
        """Odom mode: anchor odom to the first ground-truth sample so the world
        path is tracked from drifting wheel odometry (realistic stress test)."""
        p = m.pose.pose.position
        q = m.pose.pose.orientation
        oyaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                          1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        with self._gt_lock:
            gt = self._gt
        if self._anchor is None:
            if gt is None:
                return  # wait for the first ground-truth fix to anchor
            gx, gy, gyaw = gt
            self._anchor = (gx - p.x, gy - p.y, gyaw - oyaw)
        ox, oy, dyaw = self._anchor
        self.x, self.y = p.x + ox, p.y + oy
        self.yaw = math.atan2(math.sin(oyaw + dyaw), math.cos(oyaw + dyaw))
        self.have_pose = True

    def _update_pose(self):
        if self.pose_source != "odom":
            with self._gt_lock:
                gt = self._gt
            if gt is not None:
                self.x, self.y, self.yaw = gt
                self.have_pose = True

    # ---- control (pure pursuit from the REAR axle, exact for the bicycle model) ----
    def _nearest(self, rx, ry):
        return int(np.argmin((self.px - rx) ** 2 + (self.py - ry) ** 2))

    def _lookahead_point(self, i0, ld, rx, ry):
        n = len(self.px)
        i = i0
        for _ in range(n):
            dx, dy = self.px[i] - rx, self.py[i] - ry
            if dx * dx + dy * dy >= ld * ld:
                return i
            i = (i + 1) % n
        return i0

    def _curve_speed(self, i0):
        n = len(self.px)
        span = max(1, int(self.preview / self.ds))
        idx = [(i0 + k) % n for k in range(span)]
        kmax = float(np.max(self.kappa[idx])) if idx else 0.0
        if kmax < 1e-3:
            return self.v_max
        return max(self.v_min, min(self.v_max, math.sqrt(self.a_lat / kmax)))

    def tick(self):
        if self.done:
            return
        self._update_pose()
        cmd = Twist()
        if not self.have_pose:
            self.pub.publish(cmd)
            return

        # rear-axle pursuit point (wheelbase behind base_link)
        rx = self.x - 0.5 * self.wb * math.cos(self.yaw)
        ry = self.y - 0.5 * self.wb * math.sin(self.yaw)
        i0 = self._nearest(rx, ry)

        # lap counting (optional auto-stop)
        s_here = self.s[i0]
        if self.prev_s is not None:
            ds = (s_here - self.prev_s + self.total / 2) % self.total - self.total / 2
            self.lap_progress += ds
        self.prev_s = s_here
        if self.laps > 0 and self.lap_progress >= self.laps * self.total:
            self.done = True
            self.pub.publish(Twist())  # stop
            self.get_logger().info(f"path_tracker: {self.laps} laps done, stopping")
            return

        # target speed from upcoming curvature, ramp-limited
        v_target = self._curve_speed(i0)
        dv = max(-self.a_long * self.dt, min(self.a_long * self.dt, v_target - self.v_cmd))
        self.v_cmd = max(0.0, self.v_cmd + dv)
        v = max(self.v_cmd, 0.05)  # keep a floor so look-ahead/steering stay live

        ld = max(self.ld_min, min(self.ld_max, self.ld_gain * v))
        it = self._lookahead_point(i0, ld, rx, ry)
        dx, dy = self.px[it] - rx, self.py[it] - ry
        # heading error to the look-ahead point (body frame)
        alpha = math.atan2(dy, dx) - self.yaw
        alpha = math.atan2(math.sin(alpha), math.cos(alpha))
        ld_eff = max(math.hypot(dx, dy), 1e-3)
        kappa_cmd = 2.0 * math.sin(alpha) / ld_eff
        kappa_cmd = max(-self.max_kappa, min(self.max_kappa, kappa_cmd))

        # extra slow-down when badly off-heading (e.g. just after a reset)
        if abs(alpha) > 0.6:
            self.v_cmd = min(self.v_cmd, self.v_min)
            v = max(self.v_cmd, 0.05)

        cmd.linear.x = v
        cmd.angular.z = v * kappa_cmd   # Ackermann plugin: steering = atan(wb*ω/v)
        self.pub.publish(cmd)


def main():
    rclpy.init()
    node = PathTracker()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
