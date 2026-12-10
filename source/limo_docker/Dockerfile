# Robot image: ROS 2 Jazzy, the navigation packages, the test scripts and the connector server.
# Everything it needs is in this folder (vendor/ is filled by sync.sh), so the robot only needs this
# folder: docker compose up -d --build
# ros:jazzy-ros-base is multi-arch: it builds on the Jetson (arm64) and on a laptop (amd64).

# YOLO26 for object_detection, exported to ONNX here so no weights live in git and the robot image needs
# no PyTorch. Only this stage downloads Ultralytics + PyTorch (CPU); it is cached after the first build.
# If the download or export fails (no internet, a package changed), the image is still built without
# the model: everything else works, and the objects job says the model is missing.
FROM python:3.12-slim AS model
ARG YOLO_MODEL=yolo26n
WORKDIR /models
RUN (apt-get update && apt-get install -y --no-install-recommends libgl1 libglib2.0-0 \
     && pip install --no-cache-dir torch --index-url https://download.pytorch.org/whl/cpu \
     && pip install --no-cache-dir ultralytics onnx onnxslim \
     && yolo export model=${YOLO_MODEL}.pt format=onnx imgsz=640) \
    || echo "WARNING: ${YOLO_MODEL}.onnx not exported, object detection will not run"; \
    rm -rf ./*.pt /var/lib/apt/lists/*; touch /models/.keep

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

# ONNX Runtime for YOLO26 on the CPU. numpy<2: keep Ubuntu's numpy, which ROS's OpenCV is built against
RUN pip install --no-cache-dir --break-system-packages onnxruntime "numpy<2" \
    || echo "WARNING: onnxruntime not installed, object detection will not run"
COPY --from=model /models /opt/limo/models
ENV LIMO_MODELS=/opt/limo/models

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
