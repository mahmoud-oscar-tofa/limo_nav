# Robot image: ROS 2 Jazzy, the navigation packages, the test scripts and the connector server.
# Everything it needs is in this folder (vendor/ is filled by sync.sh), so the robot only needs this
# folder: docker compose up -d --build
# ros:jazzy-ros-base is multi-arch: it builds on the Jetson (arm64) and on a laptop (amd64).
FROM ros:jazzy-ros-base

SHELL ["/bin/bash", "-c"]
ENV DEBIAN_FRONTEND=noninteractive

RUN apt-get update && apt-get install -y --no-install-recommends \
        python3-pip python3-colcon-common-extensions \
    && rm -rf /var/lib/apt/lists/*

# Dependencies from the package.xml files first, so a code change does not reinstall them
COPY vendor/ws/src /opt/limo/ws/src
RUN apt-get update && rosdep update --rosdistro jazzy \
    && rosdep install --from-paths /opt/limo/ws/src --ignore-src -y --rosdistro jazzy \
    && rm -rf /var/lib/apt/lists/*

RUN source /opt/ros/jazzy/setup.bash && cd /opt/limo/ws \
    && colcon build --event-handlers console_direct- \
    && rm -rf build log

COPY vendor/server /opt/limo/server
# PEP 668: Ubuntu 24.04's python is "externally managed"; in a container installing next to it is fine
RUN pip install --no-cache-dir --break-system-packages /opt/limo/server

COPY vendor/testing /opt/limo/testing
COPY vendor/VERSIONS jobs.yaml goals_example.yaml entrypoint.sh /opt/limo/
RUN chmod +x /opt/limo/entrypoint.sh

ENV LIMO_PORT=8000 \
    RCUTILS_COLORIZED_OUTPUT=0
VOLUME /data
ENTRYPOINT ["/opt/limo/entrypoint.sh"]
