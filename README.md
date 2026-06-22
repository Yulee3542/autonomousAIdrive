# 2026 전국 대학생 AI 자율주행 경진대회 — Autonomous Stack + Digital Twin

ROS 2 autonomous-driving stack and a **lightweight Gazebo digital twin** for the
4th National University AI Autonomous Driving Competition (SKKU Suwon, 2026-08-10).

The twin lets both teams develop and test the full perception → planning → control
pipeline **before the car arrives** (practice runs 8/3–8/5), then deploy the same
ROS 2 nodes onto the real 1/5-scale vehicle by swapping only the vehicle interface.

## Stack

- **ROS 2 Jazzy** + **Gazebo Harmonic** (LTS pair, bridged by `ros_gz`), containerized.
- Matches the host's reference platform (SKKU spline-path paper): laptop + ROS 2,
  camera + LiDAR + ultrasonic, Arduino low-level control.

## Layout

```
docker/          # ROS2 Jazzy + Gazebo Harmonic image (Ubuntu 24.04 inside)
scripts/         # install_docker, build, run, teleop
sim/
  scripts/gen_track.py   # generates the track world from the rulebook dimensions
  worlds/track.sdf       # AUTO-GENERATED — do not edit by hand
  models/av_car/         # 1/5 Ackermann car: camera + 2D LiDAR + IMU
ros2_ws/src/
  av_bringup/    # launch + ros_gz bridge config
tests/smoke_test.sh
docs/
  STRATEGY.md            # competition strategy + architecture (read this first)
  RULES_SUMMARY.md       # rules → requirements + penalty cheat-sheet
  rules/  refs/          # official PDFs + reference papers
```

## Quick start

This dev box (Ubuntu 26.04, no NVIDIA GPU, headless) runs the twin **headless**.

```bash
# 0) one-time: install Docker (needs sudo)
scripts/install_docker.sh

# 1) build the image + ROS 2 workspace (also regenerates the track world)
scripts/build.sh

# 2) run the twin headless (server + ros_gz bridge)
scripts/run.sh

# 3) in another terminal: drive it
scripts/teleop.sh
#   or a quick arc:
#   ros2 topic pub /av/cmd_vel geometry_msgs/msg/Twist '{linear: {x: 0.6}, angular: {z: 0.3}}' -r 10
```

GUI (Gazebo window): this box runs GNOME/Wayland with XWayland + an Intel iGPU,
so run it **from a desktop terminal** (where `echo $DISPLAY` is set):

```bash
scripts/run.sh gui     # X11 passthrough + /dev/dri hardware rendering
```

`run.sh gui` calls `xhost +local:root` for you. Hardware-accelerated via the Intel
GPU; set `SOFTWARE_GL=1` to force software rendering if needed.

## Topics

| Topic | Type | Dir | Source |
|---|---|---|---|
| `/av/cmd_vel` | `geometry_msgs/Twist` | ROS→gz | drive command (Ackermann) |
| `/av/odom` | `nav_msgs/Odometry` | gz→ROS | wheel odometry |
| `/camera/image` | `sensor_msgs/Image` | gz→ROS | front camera |
| `/scan` | `sensor_msgs/LaserScan` | gz→ROS | 2D LiDAR |
| `/imu` | `sensor_msgs/Imu` | gz→ROS | IMU |
| `/tf`, `/joint_states`, `/clock` | — | gz→ROS | state |

## Adjusting the track

`sim/worlds/track.sdf` is generated. The centreline is the real rulebook
"guitar" loop (≈11.1 × 14.5 m envelope), reconstructed from the official CAD by
tracing its dashed centre-line — see `sim/track/` (`centerline_cad.csv` source,
`extract_centerline.py` method, `cad_overlay_check.png` fit check). `gen_track.py`
fits a periodic spline through that trace, paints the lanes/crosswalk/start/
parking/traffic-light, and exports `sim/track/centerline.csv` (x,y,s,psi,kappa) —
the single geometric source of truth that `judge.py` and `path_tracker` both
consume, so the three never drift apart.

To adjust: edit the feature anchors in `gen_track.py` (or replace
`centerline_cad.csv` with the surveyed track from the 8/3 practice) and re-run
`python3 sim/scripts/gen_track.py`. Dimensions follow the rules (850 mm road,
50 mm markings, 1000×100 mm crosswalk, 950×1500 mm parking slots).

## Controllers

- **`path_tracker`** — odom pure-pursuit on the outer-lane reference path;
  curvature-limited speed. The clean-lap time-trial baseline (`time_trial.sh`).
- **`lane_follow` + `lane_detector`** — camera PI follower + LiDAR avoidance
  FSM, for developing the on-car perception pipeline
  (`TT_CONTROLLER=camera bash sim/scripts/time_trial.sh`).

See **docs/STRATEGY.md** for the per-mission plan and next implementation steps.
