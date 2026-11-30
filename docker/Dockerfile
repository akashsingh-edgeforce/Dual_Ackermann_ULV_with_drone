# ROS 2 Humble + Gazebo Ignition Fortress image for the ackermann_bot + sjtu_drone sim.
# Build context must be the WORKSPACE ROOT (the folder that contains src/), e.g.:
#   docker build -f docker/Dockerfile -t ackermann_sim:humble .
# docker-compose.yml already sets the context to the parent of this docker/ folder.
FROM osrf/ros:humble-desktop

SHELL ["/bin/bash", "-c"]
ENV DEBIAN_FRONTEND=noninteractive

# --- Gazebo Fortress + ros_gz + sim/tooling -------------------------------------------
RUN apt-get update && apt-get install -y --no-install-recommends \
      curl gnupg lsb-release wget \
 && curl -sSL https://packages.osrfoundation.org/gazebo.gpg \
      -o /usr/share/keyrings/pkgs-osrf-archive-keyring.gpg \
 && echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/pkgs-osrf-archive-keyring.gpg] http://packages.osrfoundation.org/gazebo/ubuntu-stable $(lsb_release -cs) main" \
      > /etc/apt/sources.list.d/gazebo-stable.list \
 && apt-get update && apt-get install -y --no-install-recommends \
      ignition-fortress \
      ros-humble-ros-gz \
      ros-humble-ros-gz-bridge \
      ros-humble-ros-gz-sim \
      ros-humble-ros-gz-image \
      ros-humble-ros-gz-interfaces \
      ros-humble-teleop-twist-keyboard \
      ros-humble-xacro \
      python3-colcon-common-extensions \
      python3-rosdep \
      build-essential git \
 && rm -rf /var/lib/apt/lists/*

# (Nav2 - uncomment when you start navigation)
# RUN apt-get update && apt-get install -y --no-install-recommends \
#       ros-humble-navigation2 ros-humble-nav2-bringup \
#  && rm -rf /var/lib/apt/lists/*

WORKDIR /root/ackermann_ws

# --- build the workspace into the image (self-contained, portable) --------------------
# For live code editing instead, bind-mount src/ at runtime (see docker-compose.yml) and
# re-run `colcon build` inside the container.
COPY src ./src
RUN source /opt/ros/humble/setup.bash \
 && apt-get update \
 && rosdep update --rosdistro humble \
 && rosdep install --from-paths src --ignore-src -r -y \
 && colcon build --symlink-install \
 && rm -rf /var/lib/apt/lists/*

COPY docker/entrypoint.sh /entrypoint.sh
RUN chmod +x /entrypoint.sh
ENTRYPOINT ["/entrypoint.sh"]
CMD ["bash"]
