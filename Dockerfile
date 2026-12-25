# MPPI-ORCA (Dergachev and Yakovlev, PeerJ Computer Science 2024, e2220), CPU only.
#
# Build:
#   docker build -t mppi-ca:demo .
# Short self-checking demo (Circle scenario, differential-drive and car-like robots):
#   docker run --rm mppi-ca:demo
# One experiment of the papers, results as CSV and trajectories as NPZ in <out>:
#   docker run --rm -v <out>:/out mppi-ca:demo \
#     python3 /mppi/docker/demo/run_suite.py circle_dd --runs 10 --jobs 2 --out /out
#   (suites: circle_dd, circle_car, grid, random, iros_circle, iros_random)
#
# OR-Tools: CMakeLists.txt fetches the main branch and builds it from source. Here
# the official binary release v9.10 (May 2024, the date of tag v0.2.1 of this
# repository) is used through docker/ortools_shim; no file of the project changes.
FROM ubuntu:22.04

ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
        build-essential ca-certificates cmake curl git \
        libbz2-dev libopenblas-dev liblapack-dev zlib1g-dev \
        python3-dev python3-pip \
    && rm -rf /var/lib/apt/lists/*

RUN pip3 install --no-cache-dir --retries 10 --timeout 60 \
        numpy==1.26.3 scipy==1.10.1 matplotlib==3.7.1

ARG ORTOOLS_URL=https://github.com/google/or-tools/releases/download/v9.10/or-tools_amd64_ubuntu-22.04_cpp_v9.10.4067.tar.gz
RUN mkdir -p /opt/ortools \
    && curl -fL --retry 20 --retry-all-errors --retry-delay 5 -C - -o /opt/ortools.tar.gz "${ORTOOLS_URL}" \
    && tar -xzf /opt/ortools.tar.gz -C /opt/ortools --strip-components=1 \
    && rm /opt/ortools.tar.gz

# Submodules at the commits recorded in the repository (.gitmodules uses SSH URLs).
RUN set -e; mkdir -p /mppi/external; cd /mppi/external; \
    fetch() { mkdir -p "$2"; curl -fsSL --retry 20 --retry-all-errors --retry-delay 5 \
        "https://codeload.github.com/$1/$2/tar.gz/$3" | tar -xz -C "$2" --strip-components=1; }; \
    fetch xtensor-stack xtl fea39142693fbbc2ef19d75012bc6b46ef0a5f8c; \
    fetch xtensor-stack xsimd e9d3c17a0bea5e6f1c2ede1606da5e5359a8c6e7; \
    fetch xtensor-stack xtensor 545dd7aa78104052bb8e45c3175efff313d477dc; \
    fetch xtensor-stack xtensor-blas 23ba27706c848dcf3b8534533e3389d22d5200ba; \
    fetch xtensor-stack xtensor-python 0b34b856b002e1c396138e13621bd87d6822c8f5; \
    fetch pybind pybind11 12852cd33bdaae0fe5fecc0db39b788dbbcc7b3d

# CMakeLists.txt adds xtensor-python before pybind11, and xtensor-python then looks
# for an installed pybind11: install the same submodule commit.
RUN cmake -S /mppi/external/pybind11 -B /tmp/pybind11 -DPYBIND11_TEST=OFF \
        -DCMAKE_INSTALL_PREFIX=/opt/pybind11 \
    && cmake --install /tmp/pybind11 && rm -r /tmp/pybind11

COPY CMakeLists.txt /mppi/
COPY include /mppi/include
COPY src /mppi/src
COPY python_bind /mppi/python_bind
COPY docker/ortools_shim /mppi/docker/ortools_shim

RUN cmake -S /mppi -B /mppi/build/release -DCMAKE_BUILD_TYPE=Release \
        "-DCMAKE_PREFIX_PATH=/opt/ortools;/opt/pybind11" \
        -DFETCHCONTENT_SOURCE_DIR_OR-TOOLS=/mppi/docker/ortools_shim \
    && cmake --build /mppi/build/release --target mppi_ca_cpp -j2

COPY example /mppi/example
COPY docker/demo /mppi/docker/demo

ENV OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1 \
    PYTHONPATH=/mppi/example:/mppi/build/release
RUN useradd -m runner && mkdir /out && chown runner /out
USER runner
WORKDIR /mppi/example
CMD ["python3", "/mppi/docker/demo/run_demo.py"]
