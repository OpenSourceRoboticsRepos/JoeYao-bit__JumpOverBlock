# CLAUDE.md

## What this is

Jump Over Block (JOB), RAL 2023 (Zhuo Yao et al., DOI 10.1109/LRA.2023.3320435): a line-of-sight (LOS)
checker for grid/voxel maps of any dimension. Free space is pre-decomposed into obstacle-free axis-aligned
blocks; when a line enters a block it jumps directly to where it leaves the block instead of visiting every
cell (the "raw" LOS check). Header-only algorithm in `algorithm/`; everything else is test/benchmark code.

## Layout

- `algorithm/block_detect.h`, `block_detector_greedy.h` – block decomposition (greedy, greedy+shrink, OctoMap leaves).
- `algorithm/line_of_sight_jump_between_block.h` – `LineCrossObstacleWithBlockJump` (the JOB LOS check).
- `algorithm/surface_process_jump_block.h` – `SurfaceProcessorSparseWithJumpBlock*` wrappers (the classes the tests use);
  `...GreedyShrink<N>` is the main JOB variant, `...OctoMap` uses OctoMap free leaves as blocks (3D only).
- `algorithm/space_binary_tree/` – later "space binary tree" (SBT) work; `common.h` includes the non-standard
  `<auto_ptr.h>` and does not compile on stock Linux toolchains.
- `freeNav-base/` – git submodule (commit 81bf07b): points/lines, raw `LineCrossObstacle`, map loaders
  (Moving AI 2D `.map`, 3D `.3dmap`), random map generator, `massive_test_interfaces.h` (random LOS benchmark +
  `SingleMapLosTestDataAnalysis`), plus Qt/Pangolin/OpenCV viewers.
- `test/` – benchmark programs: `test_massive_los_check_with_jump_block.cpp` (Moving AI 3D voxel maps, JOB vs
  JOB-OctoMap vs raw), `test_massive_los_check_with_random_map.cpp` (random 2D/3D/4D maps), and GUI tests
  (`test_los_for_sparse_map`, `test_3d_block_viewer`, `test_2D_planner`, SBT tests). `test/test_data.h` holds all
  map configs; maps are bundled in `test/test_data/` (Moving AI 2D/3D maps, ~53 MB).
- `third_party/LazyThetaStar` (Theta*/Lazy Theta* with a pluggable LOS function), `third_party/ros_motion_planner`.
- `script/LOS_massive_data_analysis.py` – plots for SBT data; `script/GFS2MAP.py` – map conversion.

## Build (upstream)

Upstream `CMakeLists.txt` builds freeNav-base with every viewer and hard requirements on OpenCV, g2o, Glog,
SuiteSparse, Octomap, Pangolin, yaml-cpp, CGAL, Boost, libxml2, GLUT/OpenGL and `/usr/local/lib/libkahypar.so`.
None of that is needed for the LOS benchmarks. Binaries must run from `build/` (tests use `../test/test_data/...`).

## Docker (replication add-on)

- `Dockerfile` (Ubuntu 22.04 + Eigen + Boost + OctoMap 1.10.0 built from source) builds `docker/headless/`:
  a minimal CMake project compiling only the needed freeNav-base sources and three drivers:
  - `job_bench_3d <repeat> <cases> [maps]` – includes the upstream 3D benchmark with its `main` renamed.
  - `job_bench_random <dim> <repeat> <cases> [maps]` – same for the random-map benchmark (`JOB_SHRINK=k` env override).
  - `job_planner_2d <map> <pairs> [shrink]` – headless Lazy Theta*/Theta* with raw LOS vs JOB on a Moving AI map.
  - `los_summary.h` parses the per-case output and prints `[summary]` lines (µs per LOS check, Raw/JOB ratio,
    number of lines where JOB and raw LOS disagree).
- `docker/run_demo.sh` (default CMD) runs reduced versions of all three and prints `[demo] RESULT: PASS|FAIL`.

```
docker build -t osrr/joeyao-bit__jumpoverblock:demo .
docker run --rm --cpus=3 osrr/joeyao-bit__jumpoverblock:demo
docker run --rm --cpus=3 osrr/joeyao-bit__jumpoverblock:demo ./job_bench_3d 100 10000    # paper-scale 3D
```

Why OctoMap from source: Ubuntu 22.04's liboctomap 1.9.7 declares `OcTree::setBBXMin(point3d&)` (non-const),
and `block_detect.h` passes temporaries. The OctoMap block detection is slow (~2 min, several GB RAM on 900x390x255 maps).

<!-- osrr-prebuilt-image -->
- Prebuilt image (instead of building): the fork's GitHub Actions workflow (`.github/workflows/osrr-docker.yml`)
  builds this Dockerfile on every push to `osrr-replication` and publishes it as a public package (linux/amd64):
  `docker pull ghcr.io/opensourceroboticsrepos/joeyao-bit__jumpoverblock:demo`
  `docker tag ghcr.io/opensourceroboticsrepos/joeyao-bit__jumpoverblock:demo osrr/joeyao-bit__jumpoverblock:demo`
  then use the same `docker run` command as above. The demo itself still runs locally (data/GPU as noted above).
