# Camera image: Orbbec's ROS 2 driver for the LIMO's depth camera (Orbbec Dabai DC1: USB 2bc5:0657 depth,
# 2bc5:0557 colour). The v1 driver (OrbbecSDK_ROS2, branch main) is the one for the Dabai and the other
# OpenNI-type Orbbec cameras; the apt package ros-jazzy-orbbec-camera is the v2 driver, which has no Dabai.
# Built from Orbbec's repository at a fixed commit (Apache-2.0), so a rebuild gives the same driver.
# compose.yaml builds it as the service "camera"; start.py starts it.
FROM ros:jazzy-ros-base

SHELL ["/bin/bash", "-c"]
ENV DEBIAN_FRONTEND=noninteractive
ARG ORBBEC_REPO=https://github.com/orbbec/OrbbecSDK_ROS2.git
ARG ORBBEC_COMMIT=0ea4ab68f5b8ddf22998b7c45d251dc58ea2779e

# image_transport_plugins: the colour image also as .../compressed (what the laptop shows)
RUN apt-get update && apt-get install -y --no-install-recommends \
        git python3-colcon-common-extensions ros-jazzy-image-transport-plugins \
    && rm -rf /var/lib/apt/lists/*

RUN mkdir -p /opt/camera/src/OrbbecSDK_ROS2 && cd /opt/camera/src/OrbbecSDK_ROS2 \
    && git init -q && git fetch -q --depth 1 "$ORBBEC_REPO" "$ORBBEC_COMMIT" && git checkout -q FETCH_HEAD \
    && rm -rf .git

RUN apt-get update && rosdep update --rosdistro jazzy \
    && rosdep install --from-paths /opt/camera/src --ignore-src -y --rosdistro jazzy \
    && rm -rf /var/lib/apt/lists/*

# -j2: the robot builds this itself and also runs the other containers meanwhile (memory)
RUN source /opt/ros/jazzy/setup.bash && cd /opt/camera \
    && MAKEFLAGS=-j2 colcon build --packages-up-to orbbec_camera --cmake-args -DCMAKE_BUILD_TYPE=Release \
       --event-handlers console_direct- \
    && rm -rf build log src

COPY start.py /opt/camera/start.py
RUN chmod +x /opt/camera/start.py
CMD ["bash", "-c", "source /opt/ros/jazzy/setup.bash && source /opt/camera/install/setup.bash && exec /opt/camera/start.py"]
