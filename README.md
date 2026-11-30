# Ackermann Bot + SJTU Drone — Gazebo Fortress Simulation

A ROS 2 (Humble) + Gazebo Ignition **Fortress** simulation of two robots that share one
warehouse world, selected at launch with a single parameter:

- **`vehicle`** — a 4-wheel-drive **Ackermann** UGV (`vehicle_blue`) with 4-wheel steering,
  3D lidar, camera, IMU and GPS.
- **`drone`** — the **sjtu_drone** quadrotor (re-authored for Fortress) flown holonomically,
  with five ToF range finders (front/back/left/right/down) and a down-facing camera.

Only one robot is spawned per run; the bridge, `robot_state_publisher`, controller and RViz
config all follow the selection.

---

## Packages

| Package | Contents |
|---|---|
| `ackermann_bot` | Metapackage grouping the three below (no code). |
| `ackermann_bot_description` | URDFs, the drone SDF + mesh (`models/sjtu_drone`), worlds. |
| `ackermann_bot_bringup` | Launch files, Gazebo↔ROS bridge configs, RViz configs. |
| `ackermann_bot_control` | Ackermann controller (C++): `/cmd_vel` → 4 steering + 4 wheel. |

### Repository layout

```
<repo root>/                       # this is your src/ (no "src" wrapper on GitHub)
├── ackermann_bot/                 # metapackage
├── ackermann_bot_bringup/
│   ├── config/bridge_vehicle.yaml
│   ├── config/bridge_drone.yaml
│   ├── launch/sim.launch.py
│   └── rviz/{bringup.rviz, bringup_drone.rviz}
├── ackermann_bot_control/         # ackermann_controller + kinematics
└── ackermann_bot_description/
    ├── urdf/{ackermann_bot.urdf, sjtu_drone.urdf}
    ├── models/sjtu_drone/{sjtu_drone.sdf, model.config, quadrotor_4.dae}
    └── worlds/custom_world.sdf
```

---

## Prerequisites

- Ubuntu 22.04, **ROS 2 Humble**
- **Gazebo Ignition Fortress** + `ros_gz`
- `teleop_twist_keyboard`

```bash
sudo apt install -y ignition-fortress \
  ros-humble-ros-gz ros-humble-ros-gz-bridge ros-humble-ros-gz-sim \
  ros-humble-ros-gz-image ros-humble-ros-gz-interfaces \
  ros-humble-teleop-twist-keyboard
```

---

## Build

```bash
cd ~/ackermann_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```

---

## Run

### Vehicle (default)

```bash
ros2 launch ackermann_bot_bringup sim.launch.py            # model:=vehicle is the default
```
Drive it (second terminal):
```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

### Drone

```bash
ros2 launch ackermann_bot_bringup sim.launch.py model:=drone   # spawns at Warehouse 1 centre
```
Drive it (second terminal) — remap `/cmd_vel` → `/drone/cmd_vel`:
```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r /cmd_vel:=/drone/cmd_vel
```
Teleop keys: `i`/`,` forward/back, `j`/`l` yaw, **`t`/`b` up/down (altitude)**, hold `Shift`
+ `J`/`L` to strafe, `k` to stop (hovers in place).

### Launch arguments

| Argument | Default | Description |
|---|---|---|
| `model` | `vehicle` | `vehicle` or `drone` |
| `world` | `custom_world.sdf` | Path to the world SDF |
| `headless` | `false` | `true` = server only, no GUI |
| `rviz` | `true` | Start RViz |
| `rviz_config` | *(empty)* | Empty = `bringup.rviz` (vehicle) / `bringup_drone.rviz` (drone) |
| `rear_steering` | `false` | Vehicle only: `true` = dual Ackermann |
| `x y z yaw` | `60.65 57.74 0.2 2.419` | Vehicle spawn pose |
| `drone_x y z yaw` | `55.735 62.4635 1.75 -2.342` | Drone spawn pose (WA1 centre) |

---

## The vehicle (Ackermann)

4-wheel drive, 4-wheel steering. `/cmd_vel` (`linear.x`, `angular.z`) → `ackermann_controller`
→ 4 steering angles + 4 wheel speeds.

Key control parameters (in `ackermann_bot_control`, settable via `ros2 param set` or the launch):

| Param | Default | Note |
|---|---|---|
| `max_speed` | `1.0` m/s | Forward-speed clamp. Raise it to go faster than 1.0. |
| `max_accel` / `max_decel` | `1.5` / `3.0` | Acceleration ramp. |
| `wheel_base` / `track` | `0.60` / `0.56*` | *Set `track` to match the URDF (0.56) for exact turn geometry.* |
| `wheel_radius` | `0.14` | Matches the URDF. |

Topics: `/cmd_vel`, `/odom`, `/tf`, `/joint_states`, `/lidar/points`, `/camera/image_raw`,
`/imu/data`, `/gps/fix`.

---

## The drone (sjtu_drone, Fortress port)

The upstream sjtu_drone is a **Gazebo Classic** model and does not load in Fortress; only its
mesh is reused. Flight and sensors are rebuilt with native Fortress systems:

- **Flight:** `VelocityControl` — a holonomic `Twist` on `/drone/cmd_vel` (`linear x/y/z` + yaw).
  Holds position (hovers) at zero command. Subscribes on the gz side to
  `/model/sjtu_drone/cmd_vel`; the bridge maps ROS `/drone/cmd_vel` onto it.
- **Odometry:** `OdometryPublisher` → `odom → base_footprint` (3D).

Sensors (marker colours in the GUI):

| Sensor | Topic | Type | Colour |
|---|---|---|---|
| ToF front | `/drone/tof/front` | `LaserScan` | red |
| ToF back | `/drone/tof/back` | `LaserScan` | blue |
| ToF left | `/drone/tof/left` | `LaserScan` | green |
| ToF right | `/drone/tof/right` | `LaserScan` | yellow |
| ToF down | `/drone/tof/down` | `LaserScan` | cyan |
| Down camera | `/drone/down_camera/image_raw` | `Image` | orange |

Other topics: `/drone/cmd_vel`, `/drone/odom`, `/tf`, `/drone/down_camera/camera_info`.

RViz: set **Fixed Frame = `odom`** for the drone.

---

## Docker

A self-contained, GPU-accelerated container lives in `docker/` (see `docker/README.md` for the
full guide). Your native workflow is untouched — Docker is an alternative way to run the same
workspace.

**Prerequisites (host):** Docker + Docker Compose v2, and for the GPU path
`nvidia-container-toolkit`:
```bash
sudo apt install -y nvidia-container-toolkit
sudo nvidia-ctk runtime configure --runtime=docker
sudo systemctl restart docker
```

**Run:**
```bash
cd docker
./run.sh                 # xhost + build image + open a shell in the container
# inside the container:
ros2 launch ackermann_bot_bringup sim.launch.py model:=drone
```

What it does: builds on `osrf/ros:humble-desktop`, installs Fortress + `ros_gz` + teleop,
`colcon build`s the workspace into the image, and runs the GUI with X11 passthrough and the
NVIDIA PRIME-offload env vars. Two modes — portable (baked-in build) or live-dev (bind-mounts
`src/`, rebuild in-container). Nav2 is pre-staged (commented) in the Dockerfile for later.

> Note: if the repo root is `src/`, the `docker/` folder sits one level up at the workspace
> root. Move `docker/` into the repo (and adjust the Dockerfile's `COPY`/context paths) if you
> want it versioned together with the code.

---

## Notes

- All ROS nodes run with `use_sim_time:=true`; `/clock` is bridged (in both `bridge_*.yaml`).
- Performance on hybrid-GPU laptops: run Gazebo on the discrete GPU via PRIME offload
  (`__NV_PRIME_RENDER_OFFLOAD=1 __GLX_VENDOR_LIBRARY_NAME=nvidia`).
