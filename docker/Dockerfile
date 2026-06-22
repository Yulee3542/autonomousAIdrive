# ROS 2 Jazzy + Gazebo Harmonic (LTS pair) for the AI 자율주행 digital twin.
# Pinned to Ubuntu 24.04 inside the container so it runs reproducibly on the
# bleeding-edge Ubuntu 26.04 host and ports unchanged to the competition laptop.
FROM ros:jazzy-ros-base

ENV DEBIAN_FRONTEND=noninteractive

# Gazebo Harmonic (gz-harmonic) + the ros_gz bridge + the ROS tooling we use.
RUN apt-get update && apt-get install -y --no-install-recommends \
        ros-jazzy-ros-gz \
        ros-jazzy-ros-gz-bridge \
        ros-jazzy-ros-gz-sim \
        ros-jazzy-ros-gz-image \
        ros-jazzy-xacro \
        ros-jazzy-robot-state-publisher \
        ros-jazzy-joint-state-publisher \
        ros-jazzy-teleop-twist-keyboard \
        ros-jazzy-rviz2 \
        python3-colcon-common-extensions \
        python3-pip \
        # Headless software-GL rendering (no NVIDIA on the dev box).
        xvfb mesa-utils libgl1-mesa-dri \
    && rm -rf /var/lib/apt/lists/*

# Perception deps (separate layer so the big gz layer above stays cached).
RUN apt-get update && apt-get install -y --no-install-recommends \
        ros-jazzy-cv-bridge \
        ros-jazzy-image-transport \
        python3-opencv \
        python3-numpy \
    && rm -rf /var/lib/apt/lists/*

# GL drivers for both paths: hardware (Intel /dev/dri, fast) when a GPU is
# passed through, or software (llvmpipe) fallback when fully headless.
# Software mode is opt-in at runtime via SOFTWARE_GL=1 (see compose/run.sh),
# so GUI on the Intel iGPU stays hardware-accelerated by default.
ENV LIBGL_ALWAYS_SOFTWARE=0

# Auto-source ROS + the workspace overlay for every shell.
RUN echo 'source /opt/ros/jazzy/setup.bash' >> /root/.bashrc \
 && echo '[ -f /workspace/ros2_ws/install/setup.bash ] && source /workspace/ros2_ws/install/setup.bash' >> /root/.bashrc \
 && echo 'export GZ_SIM_RESOURCE_PATH=/workspace/sim/models:/workspace/sim/worlds${GZ_SIM_RESOURCE_PATH:+:$GZ_SIM_RESOURCE_PATH}' >> /root/.bashrc

WORKDIR /workspace
CMD ["bash"]
