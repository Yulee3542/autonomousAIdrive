#!/usr/bin/env python3
"""Lane-follow controller with a heading-based obstacle-avoidance maneuver.

Normal driving (state FOLLOW) keeps the OUTER (time-trial) lane from the camera:
  angular.z = kp_pos*(road_pos - target_pos) + kp_head*heading
road_pos > 0 means the car sits toward the OUTER edge (its RIGHT), so a positive
gain steers LEFT to recenter (calibrated in sim/scripts/sign_test.sh).

Why avoidance is NOT done on the camera: /lane/road_pos is NON-MONOTONIC across
the road -- it reads ~0 at BOTH lane centers and only the OUTER lane is a stable
equilibrium; the between-lanes region repels back toward the outer lane. So the
camera cannot regulate a lane change. Instead, when the LiDAR sees an obstacle
ahead we run a small finite-state maneuver off ODOM HEADING (which is reliable):

  FOLLOW -> OUT : turn toward the inner lane (hold a heading offset) until the
                  obstacle leaves the LiDAR front sector (we've shifted over).
  OUT   -> PASS : drive straight on the original heading, holding the inner
                  offset, until the obstacle is well behind (coast_window).
  PASS  -> BACK : turn back toward the outer lane for as long as the OUT phase
                  lasted (a time-mirrored return), so we end ~one lane over.
  BACK  -> FOLLOW: hand back to the camera, now near the outer lane where the
                  /lane/road_pos signal is a stable, usable error again.

Replace with a proper planner (spline + pure-pursuit + a real lane-change) later.
"""
import math
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32, Bool
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry


class LaneFollow(Node):
    def __init__(self):
        super().__init__("lane_follow")
        self.declare_parameter("base_speed", 0.55)
        self.declare_parameter("min_speed", 0.25)
        self.declare_parameter("kp_pos", 1.3)           # steer gain on lane position
        self.declare_parameter("ki_pos", 0.25)          # integral gain (kills the
        # steady-state offset: curves need constant steering, so pure P settles
        # ~0.12 m outside lane center -- the integral supplies that bias instead)
        self.declare_parameter("i_max", 0.35)           # clamp on the integral term
        self.declare_parameter("kp_head", 0.35)
        self.declare_parameter("target_pos", 0.0)       # 0 = hold outer-lane center
        self.declare_parameter("max_steer", 0.6)
        self.declare_parameter("lost_stop_after", 1.0)  # s without detection -> not "fresh"
        self.declare_parameter("lane_coast_window", 3.0)  # s to coast blind before stopping
        self.declare_parameter("swerve_angle", 0.45)    # rad heading offset while swerving out
        self.declare_parameter("kp_yaw", 1.6)           # steer gain on heading error (avoid)
        self.declare_parameter("avoid_speed", 0.30)     # speed during the maneuver
        self.declare_parameter("coast_window", 2.0)     # s to hold inner lane after obstacle
        self.declare_parameter("out_timeout", 4.0)      # s safety cap on the OUT phase

        self.base = float(self.get_parameter("base_speed").value)
        self.vmin = float(self.get_parameter("min_speed").value)
        self.kp = float(self.get_parameter("kp_pos").value)
        self.ki = float(self.get_parameter("ki_pos").value)
        self.imax = float(self.get_parameter("i_max").value)
        self.kh = float(self.get_parameter("kp_head").value)
        self.target = float(self.get_parameter("target_pos").value)
        self.smax = float(self.get_parameter("max_steer").value)
        self.lost_after = float(self.get_parameter("lost_stop_after").value)
        self.lane_coast = float(self.get_parameter("lane_coast_window").value)
        self.swerve_ang = float(self.get_parameter("swerve_angle").value)
        self.kp_yaw = float(self.get_parameter("kp_yaw").value)
        self.avoid_speed = float(self.get_parameter("avoid_speed").value)
        self.coast_window = float(self.get_parameter("coast_window").value)
        self.out_timeout = float(self.get_parameter("out_timeout").value)

        self.road_pos = 0.0
        self.heading = 0.0
        self.yaw = 0.0
        self.detected = False
        self.last_seen = self.get_clock().now()
        self.last_obs = self.get_clock().now() - rclpy.duration.Duration(seconds=99)
        self.obs_ahead = False
        self.avoid_dir = 0.0
        self.last_dir = 1.0    # default swerve toward inner lane (left) if unknown
        self.last_steer = 0.0  # last lane steer, reused while coasting through occlusion
        self.integ = 0.0       # integral steering term (held through occlusion)

        self.state = "FOLLOW"
        self.yaw_ref = 0.0
        self.out_dur = 0.0     # how long the OUT phase took, mirrored by BACK
        self.state_t0 = self.get_clock().now()

        self.create_subscription(Float32, "/lane/road_pos", self._pos, 10)
        self.create_subscription(Float32, "/lane/heading_error", self._head, 10)
        self.create_subscription(Bool, "/lane/detected", self._ok, 10)
        self.create_subscription(Bool, "/obstacle/ahead", self._obs, 10)
        self.create_subscription(Float32, "/obstacle/avoid_dir", self._dir, 10)
        self.create_subscription(Odometry, "/av/odom", self._odom, 10)
        self.pub = self.create_publisher(Twist, "/av/cmd_vel", 10)
        self.timer = self.create_timer(0.05, self.tick)  # 20 Hz control
        self.get_logger().info("lane_follow started")

    def _pos(self, m): self.road_pos = m.data
    def _head(self, m): self.heading = m.data
    def _obs(self, m):
        self.obs_ahead = m.data
        if m.data:
            self.last_obs = self.get_clock().now()
    def _dir(self, m):
        self.avoid_dir = m.data
        if m.data != 0.0:
            self.last_dir = m.data
    def _ok(self, m):
        self.detected = m.data
        if m.data:
            self.last_seen = self.get_clock().now()
    def _odom(self, m):
        q = m.pose.pose.orientation
        siny = 2.0 * (q.w * q.z + q.x * q.y)
        cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        self.yaw = math.atan2(siny, cosy)

    @staticmethod
    def _angdiff(a, b):
        return math.atan2(math.sin(a - b), math.cos(a - b))

    def _enter(self, state):
        self.state = state
        self.state_t0 = self.get_clock().now()

    def tick(self):
        cmd = Twist()
        now = self.get_clock().now()
        since_obs = (now - self.last_obs).nanoseconds * 1e-9
        in_state = (now - self.state_t0).nanoseconds * 1e-9

        # ---- finite-state avoidance maneuver (heading-based) ----
        if self.state == "FOLLOW":
            if self.obs_ahead:
                self.yaw_ref = self.yaw
                self._enter("OUT")
        elif self.state == "OUT":
            # swerved over once the obstacle has left the front sector (or timeout)
            if not self.obs_ahead or in_state > self.out_timeout:
                self.out_dur = in_state
                self._enter("PASS")
        elif self.state == "PASS":
            if since_obs > self.coast_window:
                self._enter("BACK")
        elif self.state == "BACK":
            # time-mirror the swerve-out so we end roughly back in the outer lane
            if in_state > self.out_dur:
                self._enter("FOLLOW")

        if self.state in ("OUT", "BACK"):
            self.integ = 0.0  # lane-frame bias is meaningless mid-maneuver
            sign = self.last_dir if self.state == "OUT" else -self.last_dir
            tgt = self.yaw_ref + self.swerve_ang * sign
            cmd.angular.z = self._clip(self.kp_yaw * self._angdiff(tgt, self.yaw))
            cmd.linear.x = self.avoid_speed
            self.pub.publish(cmd)
            return
        if self.state == "PASS":
            cmd.angular.z = self._clip(self.kp_yaw * self._angdiff(self.yaw_ref, self.yaw))
            cmd.linear.x = self.avoid_speed
            self.pub.publish(cmd)
            return

        # ---- FOLLOW: camera lane keeping (with coast-through-gap, else stop) ----
        since_lost = (now - self.last_seen).nanoseconds * 1e-9
        lane_fresh = since_lost < self.lost_after
        coasting = (not lane_fresh) and since_lost < self.lane_coast
        if not lane_fresh and not coasting:
            self.pub.publish(cmd)  # all-zero: genuinely lost -> stop
            return
        if lane_fresh:
            err = self.road_pos - self.target
            steer = (self.kp * err) + self.integ + (self.kh * self.heading)
            # anti-windup: only integrate while the command isn't saturated in
            # the direction the integral would push it further
            if abs(steer) < self.smax or steer * err < 0.0:
                self.integ += self.ki * err * 0.05
                self.integ = max(-self.imax, min(self.imax, self.integ))
                steer = (self.kp * err) + self.integ + (self.kh * self.heading)
            self.last_steer = steer
        else:
            steer = self.last_steer   # preserve curve intent through brief occlusion
        if not lane_fresh:
            speed = self.avoid_speed
        else:
            slow = min(1.0, abs(self.road_pos - self.target) + abs(self.heading))
            speed = self.base - (self.base - self.vmin) * slow
        cmd.linear.x = speed
        cmd.angular.z = self._clip(steer)
        self.pub.publish(cmd)

    def _clip(self, s):
        return max(-self.smax, min(self.smax, s))


def main():
    rclpy.init()
    node = LaneFollow()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
