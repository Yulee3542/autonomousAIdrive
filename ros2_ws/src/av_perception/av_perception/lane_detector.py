#!/usr/bin/env python3
"""Lane/road detector (OpenCV baseline) for the AI 자율주행 twin.

Tracks the white road markings as the leftmost/rightmost white columns in a near
ROI band; road_pos is the band midpoint's offset from image center, normalized by
a FIXED half-road width (so a one-sided view at a curve entry stays bounded and
correctly signed instead of spiking).

2026-07-05: added solid-vs-dashed line discrimination. The naive column search
above (and the old edge_mode's "rightmost white column") cannot tell the
dashed inner (IN) line apart from the solid outer (OUT) line -- whichever one
happens to be rightmost in a given frame wins, which is exactly backwards at
a curve entry (this is almost certainly why edge_mode was "paused mid-debug,
dives inward at curve entry" per the old lane.yaml comment). _solid_right_col
below classifies connected white blobs by how much of a WIDE vertical window
they span: a real lane boundary is continuous top-to-bottom, a dash segment
only covers part of it. Only a blob that clears the "solid" bar is used as
the outer-line reference.

Publishes:
  /lane/road_pos       std_msgs/Float32  lateral position signal, +ve = car toward
                                          the OUTER edge. NOTE: this is only a
                                          stable, monotonic error signal AROUND
                                          the OUTER (time-trial) lane -- it folds
                                          back toward 0 near the inner-lane center,
                                          so it cannot be used to regulate a lane
                                          change (the controller does avoidance on
                                          odom heading instead). 0 ~= outer-lane
                                          center.
  /lane/heading_error  std_msgs/Float32  road bend ahead, +ve = bends toward outer
  /lane/detected       std_msgs/Bool     enough white mass found in the near band
  /lane/debug_image    sensor_msgs/Image annotated camera view

White markings on uniform gray asphalt -> a grayscale threshold is robust in sim.
Swap in YOLOv8-seg later behind these same topics.
"""
import numpy as np
import cv2
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import Float32, Bool
from cv_bridge import CvBridge


class LaneDetector(Node):
    def __init__(self):
        super().__init__("lane_detector")
        self.declare_parameter("gray_thresh", 150)
        # ROI row bands as fractions of image height (below horizon, above start line)
        self.declare_parameter("near_lo", 0.58)
        self.declare_parameter("near_hi", 0.66)
        self.declare_parameter("far_lo", 0.48)
        self.declare_parameter("far_hi", 0.55)
        # Lateral position is normalized by a FIXED half-road width (px), not the
        # measured edge separation, so a one-sided view (only the outer-solid line
        # visible at a curve entry) still yields a bounded, correctly-signed error
        # instead of a divide-by-near-zero spike.
        self.declare_parameter("half_road_px", 150.0)
        # Outer-edge keeping: derive road_pos from the OUTER solid line alone
        # (rightmost white column) instead of the L/R midpoint. The midpoint's
        # zero wanders with whatever is leftmost in view (far-side markings,
        # island parking lines), which put the equilibrium ~0.1 m outside lane
        # center; the outer line is always visible from the outer lane and maps
        # to physical offset consistently. edge_ref_px = (R - cx) when the car
        # sits at outer-lane center (calibrated on the bottom straight).
        self.declare_parameter("edge_mode", True)
        self.declare_parameter("edge_ref_px", 79.0)
        # A straight outer line converges toward the vanishing point, so the
        # far band's R column sits at ~edge_far_k * (near R - cx) even with no
        # bend; heading is the deviation from that, not the raw column delta.
        self.declare_parameter("edge_far_k", 0.72)
        # In a (left) curve the outer line bends into the view, so its R column
        # sits further left than on a straight at the same lateral offset. The
        # corrected heading cleanly discriminates the sections, so the zero
        # reference is interpolated on it: ref = edge_ref_px + per_heading * h
        # (calibrated: straight h~=0.06 ref 117, curve h~=0.18 ref 78).
        self.declare_parameter("edge_ref_per_heading", -326.0)
        self.declare_parameter("min_mass", 25)       # min white px in a band to trust it
        self.declare_parameter("max_pos", 1.5)       # clamp on road_pos / heading
        # Solid-vs-dashed classification window: a taller span than either the
        # near or far band alone, so a dash-and-gap cycle (0.3m/0.3m) is likely
        # to actually show a gap somewhere inside it. A connected white blob
        # that spans >= solid_frac of this window's rows is "solid" (a real
        # lane boundary); shorter blobs are dash segments or clutter and are
        # ignored when picking the outer-line reference column.
        self.declare_parameter("solid_lo", 0.50)
        self.declare_parameter("solid_hi", 0.73)
        self.declare_parameter("solid_frac", 0.5)
        self.declare_parameter("publish_debug", True)

        self.thr = int(self.get_parameter("gray_thresh").value)
        self.near = (float(self.get_parameter("near_lo").value),
                     float(self.get_parameter("near_hi").value))
        self.far = (float(self.get_parameter("far_lo").value),
                    float(self.get_parameter("far_hi").value))
        self.half_road = float(self.get_parameter("half_road_px").value)
        self.edge_mode = bool(self.get_parameter("edge_mode").value)
        self.edge_ref = float(self.get_parameter("edge_ref_px").value)
        self.edge_far_k = float(self.get_parameter("edge_far_k").value)
        self.edge_ref_h = float(self.get_parameter("edge_ref_per_heading").value)
        self.last_heading = 0.0  # held when the far band is empty
        self.min_mass = int(self.get_parameter("min_mass").value)
        self.max_pos = float(self.get_parameter("max_pos").value)
        self.solid = (float(self.get_parameter("solid_lo").value),
                      float(self.get_parameter("solid_hi").value))
        self.solid_frac = float(self.get_parameter("solid_frac").value)
        self.publish_debug = bool(self.get_parameter("publish_debug").value)

        self.br = CvBridge()
        self.create_subscription(Image, "/camera/image", self.on_image, 10)
        self.pub_pos = self.create_publisher(Float32, "/lane/road_pos", 10)
        self.pub_head = self.create_publisher(Float32, "/lane/heading_error", 10)
        self.pub_ok = self.create_publisher(Bool, "/lane/detected", 10)
        self.pub_dbg = self.create_publisher(Image, "/lane/debug_image", 10)
        self.get_logger().info("lane_detector started (road-edge baseline)")

    def _band(self, binary, y0, y1):
        """Road center in rows [y0:y1): (center_col, left, right, mass) or None.

        Center is the midpoint of the leftmost and rightmost white columns. With
        both solid road edges in view this is the road center; with only one edge
        (curve entry) it collapses to that edge's column, which still points the
        controller the right way once normalized by a FIXED scale.
        """
        sub = binary[y0:y1, :]
        mass = int(sub.sum() // 255)
        if mass < self.min_mass:
            return None
        cols = np.where(sub.sum(axis=0) > 0)[0]
        L, R = int(cols[0]), int(cols[-1])
        return (L + R) / 2.0, L, R, mass

    def _solid_right_col(self, binary, band_y0, band_y1):
        """Rightmost column of a SOLID (continuous) white blob, restricted to
        rows [band_y0,band_y1) -- or None if no solid blob has any pixels
        there. Classification runs over the taller self.solid window so a
        dash-and-gap cycle has room to show a gap; band_y0/y1 then just reads
        off where that classified blob sits within the specific near/far
        band, which is what the caller actually wants for u/heading.
        """
        wy0, wy1 = int(binary.shape[0] * self.solid[0]), int(binary.shape[0] * self.solid[1])
        if band_y0 < wy0 or band_y1 > wy1:
            wy0, wy1 = min(wy0, band_y0), max(wy1, band_y1)
        sub = (binary[wy0:wy1, :] > 0).astype(np.uint8)
        win_h = wy1 - wy0
        num, labels = cv2.connectedComponents(sub, connectivity=8)[:2]
        best_col, best_x = None, -1
        for i in range(1, num):
            mask = labels == i
            rows = np.where(mask.any(axis=1))[0]
            if len(rows) == 0 or (rows[-1] - rows[0] + 1) < self.solid_frac * win_h:
                continue  # too short vertically -> a dash segment, not solid
            band_rows = mask[band_y0 - wy0:band_y1 - wy0, :]
            if not band_rows.any():
                continue  # this solid blob doesn't reach the requested band
            col = int(np.where(band_rows.any(axis=0))[0].max())
            blob_right = int(np.where(mask.any(axis=0))[0].max())
            if blob_right > best_x:
                best_x, best_col = blob_right, col
        return best_col

    def on_image(self, msg):
        img = self.br.imgmsg_to_cv2(msg, "bgr8")
        h, w = img.shape[:2]
        cxpx = w / 2.0
        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        _, binary = cv2.threshold(gray, self.thr, 255, cv2.THRESH_BINARY)

        near_y0, near_y1 = int(h * self.near[0]), int(h * self.near[1])
        far_y0, far_y1 = int(h * self.far[0]), int(h * self.far[1])
        n = self._band(binary, near_y0, near_y1)
        f = self._band(binary, far_y0, far_y1)

        u = 0.0
        heading = 0.0
        detected = n is not None
        if detected:
            if self.edge_mode:
                # solid-classified outer-line column, falling back to the
                # naive rightmost-white-column if no solid blob reaches that
                # band (e.g. a bend swings the outer line fully out of the
                # near band's row range for a frame or two)
                near_R = self._solid_right_col(binary, near_y0, near_y1)
                if near_R is None:
                    near_R = n[2]
                far_R = self._solid_right_col(binary, far_y0, far_y1) if f is not None else None
                if far_R is None and f is not None:
                    far_R = f[2]
                if far_R is not None:
                    # outer line bending left ahead (CCW curve) -> +, matching
                    # the controller's "+ = steer left" convention; subtract the
                    # straight-road vanishing-point convergence first
                    f_straight = cxpx + self.edge_far_k * (near_R - cxpx)
                    heading = float((f_straight - far_R) / self.half_road)
                    heading = max(-self.max_pos, min(self.max_pos, heading))
                    self.last_heading = heading
                else:
                    heading = self.last_heading
                # distance to the outer solid line; car drifting outer (right)
                # brings R toward image center -> u goes positive
                ref = self.edge_ref + self.edge_ref_h * heading
                u = float((ref - (near_R - cxpx)) / self.half_road)
                u = max(-self.max_pos, min(self.max_pos, u))
            else:
                rc = n[0]
                u = float((cxpx - rc) / self.half_road)   # +ve: car toward OUTER edge
                u = max(-self.max_pos, min(self.max_pos, u))
                if f is not None:
                    heading = float((rc - f[0]) / self.half_road)  # +ve: bends outer ahead
                    heading = max(-self.max_pos, min(self.max_pos, heading))

        self.pub_pos.publish(Float32(data=u))
        self.pub_head.publish(Float32(data=heading))
        self.pub_ok.publish(Bool(data=bool(detected)))

        if self.publish_debug:
            dbg = img.copy()
            for (band, col) in ((self.near, (0, 255, 0)), (self.far, (255, 0, 0))):
                y0, y1 = int(h * band[0]), int(h * band[1])
                cv2.rectangle(dbg, (0, y0), (w - 1, y1), col, 1)
            near_sr = far_sr = None
            if n is not None:
                y0 = int(h * self.near[0])
                cv2.line(dbg, (n[1], y0), (n[1], h), (0, 255, 0), 2)
                cv2.line(dbg, (n[2], y0), (n[2], h), (0, 255, 0), 2)
                cv2.line(dbg, (int(n[0]), y0), (int(n[0]), h), (0, 0, 255), 1)
                if self.edge_mode:
                    # yellow = the solid-classified column actually driving u/heading,
                    # may differ from the plain green rightmost-white-column above
                    near_sr = self._solid_right_col(binary, near_y0, near_y1)
                    if near_sr is not None:
                        cv2.line(dbg, (near_sr, near_y0), (near_sr, h), (0, 255, 255), 2)
            if f is not None and self.edge_mode:
                # orange = far band's solid-classified column (heading reference)
                far_sr = self._solid_right_col(binary, far_y0, far_y1)
                if far_sr is not None:
                    y0f = int(h * self.far[0])
                    cv2.line(dbg, (far_sr, y0f), (far_sr, int(h * self.far[1])), (0, 140, 255), 2)
            cv2.line(dbg, (int(cxpx), 0), (int(cxpx), h), (200, 200, 200), 1)
            cv2.putText(dbg, f"u={u:+.2f} hd={heading:+.2f} det={int(detected)}",
                        (5, 15), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (0, 255, 255), 1)
            cv2.putText(dbg, f"nearR={near_sr} farR={far_sr} cx={cxpx:.0f}",
                        (5, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.35, (0, 255, 255), 1)
            self.pub_dbg.publish(self.br.cv2_to_imgmsg(dbg, "bgr8"))


def main():
    rclpy.init()
    node = LaneDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
