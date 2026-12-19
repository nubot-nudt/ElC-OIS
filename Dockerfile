# ElC-OIS (IROS 2023): ellipsoidal clustering for open-world LiDAR instance segmentation.
# CPU-only image: C++ ellipsoidal clustering (PCL + Boost.Graph, pybind11 module) and the
# Python framework ois_framework.py (open3d KD-tree for the known-instance refinement).
#
# Build:   docker build -t osrr/nubot-nudt__elc-ois:demo .
#
# Demo (headless, self-terminating; downloads 10 SemanticKITTI seq-08 scans, ~2.5 MB each,
# from an ungated Hugging Face mirror by HTTP range requests and caches them in /data):
#          mkdir -p data && docker run --rm --user "$(id -u):$(id -g)" -v "$PWD/data:/data" \
#              osrr/nubot-nudt__elc-ois:demo
#   (without -v the scans go to the container's /data and are fetched again on every run.)
#   The close-set panoptic predictions of DS-Net / Panoptic-PolarNet that the README asks for are
#   on OneDrive/Baidu only; the demo feeds SemanticKITTI ground truth in the DS-Net label space
#   instead ("oracle" close-set input), then runs ois_framework.py --use_refinement on the scans,
#   checks the written .label files and measures how well ellipsoidal clustering alone recovers
#   the ground-truth thing instances. Ends with "[demo] RESULT: PASS" or "[demo] RESULT: FAIL".
#   Options: -e FRAMES=0,400,800 (seq-08 frame numbers), -e OUT_DIR=/data/out (results).
#
# Original usage with the authors' close-set results unzipped in <closeset> and KITTI in <kitti>:
#          docker run --rm -v <kitti>:/kitti -v <closeset>:/work/closeset_PS_labels -w /work \
#              osrr/nubot-nudt__elc-ois:demo python3 /opt/elc-ois/ois_framework.py \
#              --dataset_dir /kitti/sequences --target_set val --panoptic_segmentation_result DS-net \
#              --use_refinement
#   (ois_framework.py reads closeset_PS_labels/ and writes output/ relative to the working directory.)

FROM ubuntu:20.04

ENV DEBIAN_FRONTEND=noninteractive \
    PIP_NO_CACHE_DIR=1 \
    MAKEFLAGS=-j3

# PCL 1.10 from apt replaces the PCL 1.11.1 source build of installation.sh.
RUN apt-get update && apt-get install -y --no-install-recommends \
        build-essential cmake git ca-certificates python3-dev python3-pip \
        libpcl-dev libboost-graph-dev libboost-system-dev libboost-iostreams-dev \
        libeigen3-dev libflann-dev libgl1 libgomp1 \
    && rm -rf /var/lib/apt/lists/*

# focal's pip 20.0 does not see the manylinux_2_27 open3d wheels: upgrade pip first.
RUN python3 -m pip install "pip==24.0" \
    && python3 -m pip install "numpy==1.24.4" "tqdm==4.66.5" "open3d==0.17.0"

COPY . /opt/elc-ois
WORKDIR /opt/elc-ois

RUN git clone --depth 1 -b v2.10.4 https://github.com/pybind/pybind11.git \
        pc_cluster/ellipsoidal_clustering/third_party/pybind11 \
    && cmake -S pc_cluster/ellipsoidal_clustering -B pc_cluster/ellipsoidal_clustering/build \
        -DCMAKE_BUILD_TYPE=Release -DPYTHON_EXECUTABLE=/usr/bin/python3 \
    && cmake --build pc_cluster/ellipsoidal_clustering/build -j3 \
    && python3 -c "import sys; sys.path.insert(0, '/opt/elc-ois'); \
from pc_cluster.ellipsoidal_clustering.build import ellipsoidalClustering as m; print(m)"

RUN useradd -m -u 1000 elc && mkdir -p /data && chown elc /data
USER elc
ENV DATA_DIR=/data
CMD ["bash", "/opt/elc-ois/docker/demo/run_demo.sh"]
