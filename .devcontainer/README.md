# Dev container

ROS 2 Jazzy (`ros:jazzy-ros-base`) with GUI support (RViz, joint_state_publisher_gui) via X11.

## Build

- The build context is the repo root (`context: ".."`). [.dockerignore](../.dockerignore) keeps it small.
- A `manifests` stage reduces the workspace to `package.xml` and `*_IGNORE` files. The main stage then runs `rosdep install` on that result.
  Editing code reuses the cached rosdep layer. Only changes to a `package.xml` trigger a reinstall.
- Unresolvable rosdep keys fail the build (no `-r`).
- Extra tools that no `package.xml` declares (colcon, git, matplotlib, trimesh) are installed explicitly in the [Dockerfile](Dockerfile).

## Runtime

- The repo is bind-mounted at `/robotarm_description`. `build/`, `install/` and `log/` stay on the host.
- `--network=host` and `--ipc=host` for DDS. `--privileged` for USB/serial devices.
- X11: `initializeCommand` runs `xhost +local:docker` on the host, and `/tmp/.X11-unix` and `DISPLAY` are passed through.
- The container runs as root, so files it creates in the workspace are owned by root on the host.

After adding a dependency to a `package.xml`, run **Dev Containers: Rebuild Container**.
