# LightNav-0 on a PC with an NVIDIA GPU, for the robot (compose.yaml here). llama.cpp's own build for PCs, so
# nothing is compiled but the small shim.cpp, which is written for this llama.cpp version.
FROM ghcr.io/astral-sh/uv:0.13.15 AS uv

FROM ubuntu:24.04 AS build
RUN apt-get update && apt-get install -y --no-install-recommends g++ curl ca-certificates
ARG LLAMA=b12250
RUN mkdir /out /llama && cd /tmp \
 && curl -fsSL https://github.com/ggml-org/llama.cpp/archive/refs/tags/$LLAMA.tar.gz \
    | tar xz -C /llama --strip-components=1 llama.cpp-$LLAMA/include llama.cpp-$LLAMA/ggml/include llama.cpp-$LLAMA/tools/mtmd \
 && R=https://github.com/ggml-org/llama.cpp/releases/download/$LLAMA \
 && for part in llama cudart-llama; do \
      curl -fsSL $R/$part-$LLAMA-bin-ubuntu-cuda-12.8-x64.tar.gz | tar xz -C /out --strip-components=1 || exit 1; done \
 && cd /out && find . -type f ! -name '*.so*' ! -name LICENSE -delete && rm -f *-impl.so libllama-common* libggml-rpc*
# LightNav-0's code, without its MuJoCo demo: uv rejects that part of GitHub's archive (a file name with ':')
ARG LIGHTNAV=3015508b70fb6e30bbd66701e94c9b916dcb8df8
RUN mkdir /lightnav && curl -fsSL https://github.com/lightrobo/LightNav-0/archive/$LIGHTNAV.tar.gz \
    | tar xz -C /lightnav --strip-components=1 --exclude='*/mujoco_demo'
COPY shim.cpp /shim/
RUN g++ -O2 -std=c++17 -shared -fPIC /shim/shim.cpp -o /out/libvla.so \
      -I/llama/include -I/llama/ggml/include -I/llama/tools/mtmd -L/out -lmtmd -lllama -lggml -lggml-base \
      -Wl,-rpath-link,/out

FROM ubuntu:24.04
COPY --from=uv /uv /usr/local/bin/uv
RUN apt-get update && apt-get install -y --no-install-recommends ca-certificates libstdc++6 libgomp1 \
 && rm -rf /var/lib/apt/lists/*
ENV UV_PYTHON_INSTALL_DIR=/opt/python UV_NO_CACHE=1 VIRTUAL_ENV=/opt/venv
COPY --from=build /lightnav /tmp/lightnav
RUN uv venv -q --python 3.11 /opt/venv \
 && uv pip install torch==2.9.1 torchvision==0.24.1 --index-url https://download.pytorch.org/whl/cpu \
 && uv pip install transformers==5.8.0 'tokenizers>=0.22,<0.23' 'safetensors>=0.7' 'numpy>=2' 'pillow>=11' \
      'pyyaml>=6' 'websockets>=12' huggingface_hub \
 && uv pip install --no-deps /tmp/lightnav && rm -rf /tmp/lightnav
COPY --from=build /out /opt/vla
COPY serve.py /app/
# VLA_BACKENDS: this build keeps its GPU and CPU parts in separate files, shim.cpp loads them from there
ENV LD_LIBRARY_PATH=/opt/vla VLA_BACKENDS=/opt/vla PYTHONUNBUFFERED=1 HF_HUB_DISABLE_TELEMETRY=1
EXPOSE 8051
ENTRYPOINT ["/opt/venv/bin/python", "/app/serve.py"]
