# Jump Over Block (JOB) line-of-sight checker (RAL 2023) — headless LOS benchmarks.
#
# Only the parts of freeNav-base needed by the LOS benchmarks are compiled (docker/headless/CMakeLists.txt):
# no Qt/Pangolin/OpenCV/g2o/CGAL/kahypar viewers. Upstream test programs are wrapped unchanged
# (their main() renamed) by docker/headless/job_bench_*.cpp. All maps are bundled in test/test_data.
#
# Build:   git clone --recurse-submodules ... && docker build -t osrr/joeyao-bit__jumpoverblock:demo .
# Demo:    docker run --rm --cpus=3 osrr/joeyao-bit__jumpoverblock:demo
#            (3D Moving AI voxel maps + 2D/3D random maps + Lazy Theta* with JOB; prints [demo] RESULT: PASS|FAIL)
#          DEMO_REPEAT / DEMO_CASES / DEMO_MAPS3D / DEMO_PAIRS env vars scale the run (see docker/run_demo.sh).
# Paper-scale runs (upstream settings: 3D maps 100 repeats x 10000 cases; random maps 50 x 50000):
#          docker run --rm --cpus=3 osrr/joeyao-bit__jumpoverblock:demo ./job_bench_3d 100 10000
#          docker run --rm --cpus=3 osrr/joeyao-bit__jumpoverblock:demo ./job_bench_random 2 50 50000
#          docker run --rm --cpus=3 osrr/joeyao-bit__jumpoverblock:demo ./job_planner_2d ../test/test_data/Shanghai_0_512.map 100
FROM ubuntu:22.04
ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
        build-essential cmake git ca-certificates libeigen3-dev libboost-dev \
    && rm -rf /var/lib/apt/lists/*
# Ubuntu 22.04's liboctomap-dev (1.9.7) has OcTree::setBBXMin(point3d&) (non-const), which
# algorithm/block_detect.h cannot call with a temporary; build octomap 1.10.0 (const-ref API).
RUN git clone --depth 1 -b v1.10.0 https://github.com/OctoMap/octomap.git /tmp/octomap \
    && cmake -S /tmp/octomap/octomap -B /tmp/octomap/build -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF \
    && cmake --build /tmp/octomap/build -j3 && cmake --install /tmp/octomap/build \
    && ldconfig && rm -rf /tmp/octomap
COPY . /job
# binaries live in /job/build because the upstream tests use paths like ../test/test_data/...
RUN cmake -S /job/docker/headless -B /job/build -DCMAKE_BUILD_TYPE=None \
    && cmake --build /job/build -j3
WORKDIR /job/build
CMD ["bash", "/job/docker/run_demo.sh"]
