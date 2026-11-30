# Docker setup — ackermann_bot + sjtu_drone (ROS 2 Humble + Gazebo Fortress)

Self-contained, GPU-accelerated container for the simulation. Your native workflow is
untouched — this is an alternative way to run the same workspace.

## Where the files go

Put this `docker/` folder inside your workspace root, and the `.dockerignore` at the root:

```
ackermann_ws/
├── src/
│   ├── ackermann_bot_description/
│   ├── ackermann_bot_bringup/
│   └── ackermann_bot_control/
├── .dockerignore          <-- from this delivery (workspace root)
└── docker/                <-- this folder
    ├── Dockerfile
    ├── docker-compose.yml
    ├── entrypoint.sh
    ├── run.sh
    └── README.md
```

## Prerequisites (host)

- Docker + Docker Compose v2 (`docker compose`)
- For the GPU path (your RTX 3050): **nvidia-container-toolkit**
  ```bash
  sudo apt install -y nvidia-container-toolkit
  sudo nvidia-ctk runtime configure --runtime=docker
  sudo systemctl restart docker
  ```
  No NVIDIA runtime? See the fallback note in `docker-compose.yml` (software rendering).

## Run

```bash
cd ackermann_ws/docker
./run.sh                    # xhost + build image + drop you into a container shell
```

Inside the container:
```bash
# car (default)
ros2 launch ackermann_bot_bringup sim.launch.py

# drone
ros2 launch ackermann_bot_bringup sim.launch.py robot:=drone

# second shell into the same running container (for teleop):
#   docker exec -it ackermann_sim bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard                       # car
ros2 run teleop_twist_keyboard teleop_twist_keyboard \
     --ros-args -r /cmd_vel:=/drone/cmd_vel                                # drone
```

## Modes

- **Portable image** — the Dockerfile `colcon build`s your packages into the image, so the
  container is self-contained. Good for sharing/CI.
- **Live editing** — `docker-compose.yml` bind-mounts `../src` over the image's copy, so edits
  on the host appear in the container. After editing, rebuild inside the container:
  ```bash
  cd /root/ackermann_ws && colcon build --symlink-install && source install/setup.bash
  ```
  (Comment out the `../src:...` volume to run purely the baked-in version.)

## Notes

- `network_mode: host` + `ipc: host` keep ROS 2 DDS discovery and Gazebo transport working
  exactly as they do natively.
- The entrypoint sources ROS + the workspace and sets `IGN_GAZEBO_RESOURCE_PATH` so the drone
  mesh (`model://sjtu_drone/...`) resolves.
- Nav2 is pre-staged (commented) in the Dockerfile — uncomment that block when you start
  navigation.
- First build is slow (downloads Fortress + desktop). Rebuilds are cached.
