# syntax=docker/dockerfile:1

# Reduce the workspace to package manifests so code edits don't invalidate the rosdep layer.
FROM ros:jazzy-ros-base AS manifests
COPY . /ws
RUN find /ws -type f ! -name package.xml ! -name COLCON_IGNORE ! -name AMENT_IGNORE ! -name CATKIN_IGNORE -delete \
    && find /ws -mindepth 1 -type d -empty -delete

FROM ros:jazzy-ros-base

ENV DEBIAN_FRONTEND=noninteractive \
    PIP_NO_CACHE_DIR=1

# Tools not declared in any package.xml.
RUN apt-get update && apt-get install -y \
    python3-pip \
    python3-venv \
    git \
    python3-colcon-common-extensions \
    python3-rosdep \
    python3-matplotlib \
    && rm -rf /var/lib/apt/lists/*

# trimesh has no apt package; pip is externally-managed in this image (PEP 668)
RUN pip3 install --break-system-packages trimesh

COPY --from=manifests /ws /tmp/manifests
RUN apt-get update \
    && (rosdep init || true) \
    && rosdep update --rosdistro ${ROS_DISTRO} \
    && rosdep install --from-paths /tmp/manifests --ignore-src -y --rosdistro ${ROS_DISTRO} \
    && rm -rf /var/lib/apt/lists/* /tmp/manifests

WORKDIR /robotarm_description

RUN echo "source /opt/ros/$ROS_DISTRO/setup.bash" >> ~/.bashrc
