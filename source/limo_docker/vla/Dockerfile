# LightNav-0 on the robot's own GPU (service vla): llama.cpp does the eyes and the words, LightNav-0's
# own code everything around them. CUDA_TAG: 11.4.19 for JetPack 5, 12.2.12 for JetPack 6 (setup.sh).
ARG CUDA_TAG=11.4.19

FROM ghcr.io/astral-sh/uv:0.13.15 AS uv

FROM nvcr.io/nvidia/l4t-cuda:${CUDA_TAG}-devel AS build
COPY --from=uv /uv /usr/local/bin/uv
RUN apt-get update && apt-get install -y --no-install-recommends g++-10 ninja-build git ca-certificates \
 && rm -rf /var/lib/apt/lists/* \
 && UV_TOOL_BIN_DIR=/usr/local/bin uv tool install cmake==3.31.6
# b12250 (10 Nov 2026) is the newest that still compiles with CUDA 11.4
RUN git clone -q --depth 1 -b b12250 https://github.com/ggml-org/llama.cpp /llama
# 87: the Orin's GPU and no other. Two at a time: more does not fit in 8 GB
ARG BUILD_JOBS=2
RUN cmake -S /llama -B /llama/build -G Ninja -DCMAKE_BUILD_TYPE=Release -DBUILD_SHARED_LIBS=ON \
      -DCMAKE_C_COMPILER=gcc-10 -DCMAKE_CXX_COMPILER=g++-10 \
      -DCMAKE_CUDA_COMPILER=/usr/local/cuda/bin/nvcc -DCMAKE_CUDA_HOST_COMPILER=/usr/bin/g++-10 \
      -DGGML_CUDA=ON -DGGML_CUDA_NO_VMM=ON -DCMAKE_CUDA_ARCHITECTURES=87-real \
      -DGGML_NATIVE=OFF -DGGML_CPU_ARM_ARCH=armv8.2-a+dotprod+fp16 -DGGML_OPENMP=OFF \
      -DLLAMA_BUILD_COMMON=OFF -DLLAMA_BUILD_TOOLS=OFF -DLLAMA_BUILD_TESTS=OFF -DLLAMA_BUILD_EXAMPLES=OFF \
      -DLLAMA_BUILD_SERVER=OFF -DLLAMA_BUILD_APP=OFF -DLLAMA_OPENSSL=OFF -DLLAMA_BUILD_MTMD=ON -DMTMD_VIDEO=OFF \
 && cmake --build /llama/build -j "$BUILD_JOBS"
COPY shim.cpp /shim/
RUN mkdir /out && find /llama/build -name '*.so*' -exec cp -a {} /out/ \; \
 && g++-10 -O2 -std=c++17 -shared -fPIC /shim/shim.cpp -o /out/libvla.so \
      -I/llama/include -I/llama/ggml/include -I/llama/tools/mtmd -L/out -lmtmd -lllama -lggml -lggml-base \
      -Wl,-rpath-link,/out

FROM nvcr.io/nvidia/l4t-cuda:${CUDA_TAG}-runtime
COPY --from=uv /uv /usr/local/bin/uv
RUN apt-get update && apt-get install -y --no-install-recommends ca-certificates libstdc++6 \
 && rm -rf /var/lib/apt/lists/*
ENV UV_PYTHON_INSTALL_DIR=/opt/python UV_NO_CACHE=1 VIRTUAL_ENV=/opt/venv
# PyTorch for the CPU: it only prepares the pictures. --no-deps: LightNav-0 would pull another PyTorch
RUN uv venv -q --python 3.11 /opt/venv \
 && uv pip install torch==2.9.1 torchvision==0.24.1 --index-url https://download.pytorch.org/whl/cpu \
 && uv pip install transformers==5.8.0 'tokenizers>=0.22,<0.23' 'safetensors>=0.7' 'numpy>=2' 'pillow>=11' \
      'pyyaml>=6' 'websockets>=12' huggingface_hub \
 && uv pip install --no-deps \
      https://github.com/lightrobo/LightNav-0/archive/3015508b70fb6e30bbd66701e94c9b916dcb8df8.tar.gz
COPY --from=build /out /opt/vla
COPY serve.py /app/
ENV LD_LIBRARY_PATH=/opt/vla:/usr/local/cuda/lib64:/usr/lib/aarch64-linux-gnu/tegra PYTHONUNBUFFERED=1 HF_HUB_DISABLE_TELEMETRY=1
EXPOSE 8051
ENTRYPOINT ["/opt/venv/bin/python", "/app/serve.py"]
