# Robot image: ROS 2 Jazzy, the navigation packages, the test scripts and the connector server.
# Everything it needs is in this folder (vendor/ is filled by sync.sh), so the robot only needs this
# folder: docker compose up -d --build
# ros:jazzy-ros-base is multi-arch: it builds on the Jetson (arm64) and on a laptop (amd64).

# YOLO26 for object_detection, exported to ONNX here so no weights live in git and the robot image needs
# no PyTorch. Only this stage downloads Ultralytics + PyTorch (CPU); it is cached after the first build.
# If the download or export fails (no internet, a package changed), the image is still built without
# the model: everything else works, and the objects job says the model is missing.
# YOLO_IMGSZ: the size the model sees. 416, not 640: 2.4 times less work per frame on the robot's CPU, which
# the detector shares with SLAM; a chair or a backpack across the room is still 20 pixels big.
# YOLO_MODEL yolo26n-seg: the same boxes plus each object's outline, so the distance is read from the
# object's own depth pixels, not from the floor and wall around it (about 15 % slower than yolo26n).
FROM python:3.12-slim AS model
ARG YOLO_MODEL=yolo26n-seg
WORKDIR /models
RUN (apt-get update && apt-get install -y --no-install-recommends libgl1 libglib2.0-0 \
     && pip install --no-cache-dir torch --index-url https://download.pytorch.org/whl/cpu \
     && pip install --no-cache-dir ultralytics onnx onnxslim) \
    || echo "WARNING: Ultralytics not installed, object detection will not run"; \
    rm -rf /var/lib/apt/lists/*
ARG YOLO_IMGSZ=416
RUN yolo export model=${YOLO_MODEL}.pt format=onnx imgsz=${YOLO_IMGSZ} \
    || echo "WARNING: ${YOLO_MODEL}.onnx not exported, object detection will not run"; \
    rm -rf ./*.pt; touch /models/.keep

FROM ros:jazzy-ros-base

SHELL ["/bin/bash", "-c"]
ENV DEBIAN_FRONTEND=noninteractive

RUN apt-get update && apt-get install -y --no-install-recommends \
        python3-pip python3-colcon-common-extensions python3-pytest \
    && rm -rf /var/lib/apt/lists/*

# The big ROS packages the workspace uses, in one apt run and before anything of ours: this layer only
# changes when this list does, so a new or changed package.xml no longer reinstalls Nav2 and SLAM (rosdep
# below then only adds what is missing, in seconds). rosdep installs one package per apt run, each
# reading the package lists again: this way it is one run. No recommends: they are not needed to run.
RUN apt-get update && apt-get install -y --no-install-recommends \
        ros-jazzy-slam-toolbox ros-jazzy-nav2-smac-planner ros-jazzy-nav2-regulated-pure-pursuit-controller \
        ros-jazzy-nav2-planner ros-jazzy-nav2-navfn-planner ros-jazzy-nav2-map-server ros-jazzy-nav2-costmap-2d \
        ros-jazzy-nav2-controller ros-jazzy-nav2-collision-monitor ros-jazzy-nav2-bt-navigator \
        ros-jazzy-nav2-behaviors ros-jazzy-nav2-velocity-smoother ros-jazzy-nav2-lifecycle-manager \
        ros-jazzy-nav2-simple-commander ros-jazzy-nav2-msgs ros-jazzy-twist-mux ros-jazzy-teleop-twist-joy \
        ros-jazzy-joy ros-jazzy-vision-msgs ros-jazzy-sensor-msgs-py ros-jazzy-rosbag2-storage-mcap \
        python3-opencv python3-numpy python3-yaml alsa-utils \
    && apt-get clean && rm -rf /var/lib/apt/lists/*

# Layer order = how often it changes: the slow installs (pip, models, apt dependencies) first, the
# code last. A code change then only rebuilds the workspace (colcon) and the small layers after it,
# not 15 minutes of downloads. Changing a package.xml reruns rosdep; changing pyproject.toml reruns
# the server's dependencies.

# ONNX Runtime for YOLO26 on the CPU. numpy<2: keep numpy 1.x, which ROS's OpenCV is built against
RUN pip install --no-cache-dir --break-system-packages onnxruntime "numpy<2" \
    || echo "WARNING: onnxruntime not installed, object detection will not run"
COPY --from=model /models /opt/limo/models
ENV LIMO_MODELS=/opt/limo/models

# vln_mpc (LightNav-0's MPC) needs CasADi, which has no apt package
RUN pip install --no-cache-dir --break-system-packages "casadi>=3.7,<4" \
    || echo "WARNING: casadi not installed, the LightNav-0 approach will not run (Nav2 approach instead)"


# The connector server's dependencies (from its pyproject.toml), without its code
COPY vendor/server/pyproject.toml /tmp/server/pyproject.toml
RUN python3 -c "import tomllib; print('\n'.join(tomllib.load(open('/tmp/server/pyproject.toml', 'rb'))['project']['dependencies']))" \
    > /tmp/server/requirements.txt \
    && pip install --no-cache-dir --break-system-packages -r /tmp/server/requirements.txt && rm -rf /tmp/server

# The workspace's apt dependencies, from the package.xml files alone (sync.sh copies them to
# vendor/deps): a code change does not reinstall them
COPY vendor/deps /opt/limo/deps
RUN apt-get update && rosdep update --rosdistro jazzy \
    && rosdep install --from-paths /opt/limo/deps --ignore-src -y --rosdistro jazzy --skip-keys ament_python \
    && apt-get clean && rm -rf /var/lib/apt/lists/*

COPY vendor/ws/src /opt/limo/ws/src
RUN source /opt/ros/jazzy/setup.bash && cd /opt/limo/ws \
    && colcon build --event-handlers console_direct- --cmake-args -DCMAKE_BUILD_TYPE=Release \
    && rm -rf build log \
    && find /opt/limo/ws/install -path '*/lib/*' -type f \( -name '*.py' -o -name '*.sh' \) -exec chmod +x {} +
# (scripts committed from Windows lose their executable bit, and ros2 run only finds executables)

COPY vendor/server /opt/limo/server
# PEP 668: Ubuntu 24.04's python is "externally managed"; in a container installing next to it is fine
RUN pip install --no-cache-dir --break-system-packages /opt/limo/server

# The app's web build (sync.sh builds it), served by the connector at /app/
COPY vendor/app /opt/limo/app
ENV LIMO_APP_DIR=/opt/limo/app

# The operator's web page (plain HTML, CSS and JavaScript: nothing to build), at /ui/
COPY ui /opt/limo/ui
ENV LIMO_UI_DIR=/opt/limo/ui LIMO_SETTINGS=/data/settings.json

COPY vendor/testing /opt/limo/testing
# job test_units: every unit suite (our packages' tests in the workspace + the integration track's)
COPY vendor/suites /opt/limo/suites
ENV LIMO_WS=/opt/limo/ws LIMO_SUITES=/opt/limo/suites
COPY vendor/VERSIONS jobs.yaml goals_example.yaml entrypoint.sh /opt/limo/
RUN chmod +x /opt/limo/entrypoint.sh

ENV LIMO_PORT=8000 \
    RCUTILS_COLORIZED_OUTPUT=0
# last, so another model does not rebuild the layers above
# the detector's model "auto" = this one (.env YOLO_MODEL also sets it at run time, without a rebuild,
# for another exported file or one in /data/models)
ARG YOLO_MODEL=yolo26n-seg
ENV YOLO_MODEL=${YOLO_MODEL}
VOLUME /data
ENTRYPOINT ["/opt/limo/entrypoint.sh"]
