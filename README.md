# Unitree Jetson Agent

`unitree-robot-agent` is the Jetson-side gateway for the existing Unitree App
and server. It replaces the old wyz-to-Jetson ROS bridge: the container joins
the Jetson's local ROS2 domain and publishes `std_msgs/Int32` to
`/app_publish`. The existing Jetson navigation stack remains on the host.

## Architecture

```text
App -> server HTTP/WebSocket -> agent container -> /app_publish -> host B2 listener -> host task scripts
                                -> A8 UDP/RTSP -> MediaMTX
```

The fixed command contract is `1=start`, `2=explain`, `3=return charging`,
`4=shutdown`, `5=pause`, and `6=resume`. Blue and yellow explanations both
publish `2`; the selected route remains available to the server/UI state.

## Repository layout

- `robot-agent/`: ARM64 ROS2 Humble gateway image and Python source.
- `jetson/`: host-local `/app_publish` listener, parameter template, and safe
  shutdown wrapper.
- `compose.yaml`: production container definition for Jetson.
- `scripts/`: local ARM64 build checks and Jetson setup helper.

## Local Windows build

Install Docker Desktop with Linux containers and WSL2 support, then run:

```powershell
cd D:\unitree_agent
.\scripts\build-arm64.ps1
```

This builds the ARM64 image, runs the agent self-test, and validates Compose.
Windows cannot validate the real A8 network or host ROS2 DDS path.

To export the verified image for a Jetson without registry access:

```powershell
docker save unitree-robot-agent:local -o unitree-robot-agent-arm64.tar
```

## Jetson deployment

Jetson prerequisites are Ubuntu 22.04, JetPack 6, ROS2 Humble, Docker Engine
with Compose, and the existing navigation/task workspace.

1. Copy or clone this repository on Jetson and create the runtime state path:

   ```sh
   cp .env.example .env
   chmod 600 .env
   mkdir -p /var/lib/unitree-agent
   ```

2. Set the real server token, A8 settings, and RTSP publish URL in `.env`.
   Never commit that file.
3. Build locally on Jetson with `docker compose build`, or import the tar file
   with `docker load -i unitree-robot-agent-arm64.tar`.
4. Add `jetson/b2_app_listener.cpp` to the existing ROS2 workspace. Install
   `jetson/config/b2_app_listener.yaml` and replace blank commands `3`, `5`,
   and `6` with the existing return, pause, and resume programs. Commands are
   host-local fixed configuration, never App-provided shell text.
5. Install the shutdown wrapper and sudoers rule using:

   ```sh
   sudo ./scripts/jetson-install.sh
   ```

   Replace `jetson` in `jetson/systemd/unitree-safe-poweroff.sudoers` with the
   account running the B2 listener before installation.
6. Start the host ROS2 navigation stack and B2 listener, then start the
   gateway with `docker compose up -d`.

The Compose service intentionally uses host networking and IPC so it joins the
host ROS2 DDS domain and reaches the A8. It does not use `privileged`, mount
the Docker socket, mount host task scripts, or gain systemd/DBus access.
Command `4` is only a local ROS2 publication; the root-owned host wrapper
performs the actual poweroff.

## Validation

On Jetson, subscribe before App testing:

```sh
source /opt/ros/humble/setup.bash
ros2 topic echo /app_publish std_msgs/msg/Int32
```

Test App/server commands `1` through `6`, A8 gimbal and zoom, stream start and
stop, server reconnect, A8 link loss, and a stopped B2 listener. The container
should report failures through server status/ack and must never power off the
host directly.

## Operations

```sh
docker compose logs -f unitree-robot-agent
docker compose pull && docker compose up -d --build
docker compose down
```

To roll back, load a previously exported image tag, set that image in
`compose.yaml`, and run `docker compose up -d`.
