---
venue: RAL
year: 2023
repo: JoeYao-bit__JumpOverBlock
url: https://github.com/JoeYao-bit/JumpOverBlock
commit: b844429
paper: "Jump Over Block (JOB): An Efficient Line-of-Sight Checker for Grid/Voxel Maps With Sparse Obstacles"
languages: C++ (header-only algorithm; CMake)
ros: none
upstream_docker: none
replication_files: CLAUDE.md, Dockerfile, .dockerignore, docker/run_demo.sh, docker/headless/CMakeLists.txt, docker/headless/job_bench_3d.cpp, docker/headless/job_bench_random.cpp, docker/headless/job_planner_2d.cpp, docker/headless/los_summary.h
base_image: ubuntu:22.04
gpu_required: "no"
data: bundled (test/test_data, 53 MB, Moving AI 2D maps + 3D Warframe voxel maps; random maps generated)
demo: "headless upstream LOS benchmarks (main() renamed): JOB vs JOB-OctoMap vs raw LOS on 4 Moving AI 3D voxel maps, JOB vs raw on random 2D/3D maps, plus Lazy Theta*/Theta* with raw LOS vs JOB on Shanghai_0_512"
run_command: docker build -t osrr/joeyao-bit__jumpoverblock:demo . && docker run --rm --cpus=3 osrr/joeyao-bit__jumpoverblock:demo
result: success
result_detail: "19 Moving AI 3D voxel maps x 10000 lines x 100 repeats: JOB 0.36-1.84 us/check vs raw 1.4-7.3 us, speedup 2.4-5.3x (mean 3.9x; paper about 5-6x), 0 LOS mismatches; random 2D 500x500: 6.1x at 3% occupancy down to 2.4x at 15%; Lazy Theta*/Theta* on Shanghai_0_512 1.5x faster with identical paths; demo PASS"
fixes: headless CMake compiling only the freeNav-base sources the LOS tests need (upstream needs Qt/Pangolin/OpenCV/g2o/CGAL/kahypar...); OctoMap 1.10.0 from source (22.04's 1.9.7 has non-const setBBXMin); upstream test mains wrapped by drivers with CLI repeat/cases/maps; planner driver treats a==b LOS as free (raw and JOB both report it blocked, so Lazy Theta* fails at its first check)
image_size: 653 MB
build_minutes: 3
work_minutes: 75
date: "2026-12-07"
---

## Summary
JOB is a header-only C++ line-of-sight checker. It decomposes free space into obstacle-free blocks and jumps
across them instead of visiting every cell. The upstream CMake drags in all freeNav-base viewers (Qt, Pangolin,
OpenCV, g2o, CGAL, a hard-coded `/usr/local/lib/libkahypar.so`, ...). None of that is needed for the
benchmarks, so a small headless CMake project (`docker/headless/`) compiles only the required freeNav-base
sources. It wraps the upstream benchmark programs unchanged: `#define main ...` plus `#include` of the test `.cpp`.
All maps are bundled. JOB returned exactly the same LOS result as the raw check on every one of 190,000
voxel-map lines, 400,000 random-2D lines and 16,000 random-3D lines. On the paper's 3D Moving AI (Warframe)
maps it is 2.4-5.3x faster than raw LOS (mean 3.9x). The paper reports about 1/6-1/5 of raw cost (5-6x). The
same direction holds and the A* maps come close (4.8-5.3x), while the absolute ratios are somewhat lower on a
busy host.

## Repository
- `algorithm/` (header-only JOB: block detection, `LineCrossObstacleWithBlockJump`, `SurfaceProcessorSparseWithJumpBlock*`),
  `algorithm/space_binary_tree/` (later SBT work, needs non-standard `<auto_ptr.h>`).
- Submodule `freeNav-base` at 81bf07b (`git submodule update --init`; it has no nested submodules):
  geometry, raw `LineCrossObstacle`, map loaders, `massive_test_interfaces.h` (random LOS benchmark harness).
- Benchmarks: `test/test_massive_los_check_with_jump_block.cpp` (19 3D voxel maps: JumpBlock = greedy+shrink
  blocks, JumpBlockOcM = OctoMap free leaves as blocks, Raw = cell-by-cell), `test_massive_los_check_with_random_map.cpp`
  (random cubic obstacles, 2D/3D/4D). `test_los_for_sparse_map`, `test_3d_block_viewer`, `test_2D_planner`
  and `test_detect_best_block_width` are GUI/gtest viewers (OpenCV canvas / Pangolin). `test_2D_planner` is an
  interactive click-to-plan tool that compares SBT variants, not JOB.
- Data: `test/test_data/` (53 MB): Moving AI 2D `.map`, 3D `.3dmap` + `.3dscen`, GFS png maps. Nothing to download.
- README is one line. No Dockerfile.

## Steps
1. `git submodule update --init --recursive` gave freeNav-base 81bf07b. Read the CMake files and tests. The upstream
   build needs about 15 packages for viewers, and the LOS benchmarks need only Eigen, Boost (string algo) and OctoMap.
2. Wrote `docker/headless/CMakeLists.txt` (same `-Os -std=c++17` flags as upstream) and three drivers:
   - `job_bench_3d.cpp`: includes the upstream 3D test with `main` renamed. It takes repeat, cases and the map
     list from the CLI and keeps `minimum_block_width=3` as in upstream main. It sets `srand(0)` per map.
   - `job_bench_random.cpp`: the same for the random-map test (dim 2/3/4). An optional env `JOB_SHRINK` overrides the shrink level.
   - `los_summary.h`: parses the upstream per-line output files. For each method it reports us per single
     check, cells visited, and the Raw/JOB ratio. It also counts lines where a method's collide flag differs
     from the first method's. Upstream `SingleMapLosTestDataAnalysis` only prints "not the same" lines.
   - `job_planner_2d.cpp`: a headless replacement for the GUI `test_2D_planner`. It runs Lazy Theta* and Theta*
     (third_party/LazyThetaStar, weight 1) on a Moving AI map with raw LOS or JOB (`SurfaceProcessorSparseWithJumpBlockGreedyShrink<2>`).
3. First build on Ubuntu 22.04 with liboctomap-dev 1.9.7 failed:
   `block_detect.h:620: error: cannot bind non-const lvalue reference of type 'octomap::point3d&' to an rvalue`
   (`setBBXMin(point3d&)`). Fix: build OctoMap v1.10.0 from source in the Dockerfile (its API takes a const ref).
4. Planner, first try on den520d: Lazy Theta* found 0/10 paths. freeNav `LineCrossObstacle` returns "blocked"
   for pt1 == pt2, and Lazy Theta*'s first check is LOS(parent(start)=start, start). The adaptor now treats
   a == b as visible for both raw and JOB. den520d also yields 0 JOB blocks (57% occupied, mostly out-of-bounds),
   so the planner uses Shanghai_0_512 (25% occupied, 23 blocks).
5. The 3D random maps (100^3, 10-voxel cubes) with the upstream shrink level 3 detect 0 blocks, and then JOB is
   slower than raw (0.45-0.76x). With `JOB_SHRINK=1` it gets 52-108 blocks and is 1.2-2.0x faster (smoke test, 2000 lines).
6. Ran the default demo (3.5 min) and paper-scale runs (3D: 100 repeats x 10000 lines on all 19 maps, 34 min,
   dominated by the OctoMap block detection at up to about 2 min and 7.5 GB RAM per map; random 2D: 50 x 50000;
   planner: 100 pairs).

## Result
Default demo (`docker run --rm --cpus=1.5 ...`, host load 9-10 on 16 cores, single thread):
```
[summary] Simple cases=2000 ... JumpBlock 0.458us/check | JumpBlockOcM 1.271us/check | Raw 1.536us/check | Raw/JumpBlock=3.357x | Raw/JumpBlockOcM=1.209x | mismatches=0
[summary] A1 cases=2000 ... JumpBlock 1.601us/check | JumpBlockOcM 3.881us/check | Raw 7.563us/check | Raw/JumpBlock=4.725x | Raw/JumpBlockOcM=1.949x | mismatches=0
[summary] DB1 cases=2000 ... Raw/JumpBlock=3.027x | Raw/JumpBlockOcM=1.792x | mismatches=0
[demo] dim=2 maps=8 total_mismatches=0
[demo] dim=3 maps=8 total_mismatches=0
[planner] LazyThetaStar: LOS time Raw/JOB=1.54955x, planning time Raw/JOB=1.40832x, pairs with different path length=0
[planner] ThetaStar: LOS time Raw/JOB=1.57571x, planning time Raw/JOB=1.47451x, pairs with different path length=0
[demo] RESULT: PASS
```

Paper-scale 3D run (`./job_bench_3d 100 10000`, upstream settings; uptime load 13.1 at start, 11.1 at end; --cpus=1.5), us per LOS check:

| map | collide % | JOB | JOB-OctoMap | Raw | Raw/JOB | Raw/JOB-OcM | mismatches |
|---|---|---|---|---|---|---|---|
| Simple | 2.8 | 0.359 | 1.052 | 1.407 | 3.92 | 1.34 | 0 |
| Complex | 22.0 | 0.920 | 2.124 | 2.246 | 2.44 | 1.06 | 0 |
| A1 | 9.6 | 1.406 | 3.423 | 7.292 | 5.19 | 2.13 | 0 |
| A2 | 10.4 | 1.274 | 3.233 | 6.762 | 5.31 | 2.09 | 0 |
| A3 | 11.8 | 1.409 | 3.324 | 6.816 | 4.84 | 2.05 | 0 |
| A4 | 10.7 | 1.334 | 3.363 | 6.976 | 5.23 | 2.07 | 0 |
| A5 | 12.6 | 1.486 | 3.412 | 7.165 | 4.82 | 2.10 | 0 |
| BC1 | 22.4 | 1.821 | 3.471 | 6.023 | 3.31 | 1.74 | 0 |
| BC2 | 23.5 | 1.844 | 3.719 | 6.120 | 3.32 | 1.65 | 0 |
| DA1 | 15.9 | 1.685 | 3.081 | 5.346 | 3.17 | 1.74 | 0 |
| DA2 | 18.0 | 1.679 | 3.208 | 5.135 | 3.06 | 1.60 | 0 |
| DB1 | 18.1 | 1.355 | 2.399 | 4.457 | 3.29 | 1.86 | 0 |
| DB2 | 16.2 | 1.288 | 2.328 | 4.590 | 3.56 | 1.97 | 0 |
| DC1 | 16.2 | 1.394 | 2.610 | 5.038 | 3.61 | 1.93 | 0 |
| DC2 | 18.0 | 1.507 | 2.869 | 5.071 | 3.37 | 1.77 | 0 |
| EB1 | 13.1 | 1.390 | 2.659 | 5.999 | 4.31 | 2.26 | 0 |
| EB2 | 11.7 | 1.418 | 2.572 | 6.123 | 4.32 | 2.38 | 0 |
| EC1 | 15.0 | 1.683 | 3.290 | 6.347 | 3.77 | 1.93 | 0 |
| EC2 | 13.4 | 1.617 | 3.261 | 6.266 | 3.88 | 1.92 | 0 |

Cells visited per check: JOB 6-47 vs raw 62-331.

Random 2D maps, paper scale (`./job_bench_random 2 50 50000`, load about 9-12):
grid_2D_1 (3.2% occupied) 6.06x, grid_2D_2 (6.3%) 4.56x, grid_2D_3 (8.8%) 3.37x, grid_2D_4 (12.2%) 3.66x,
grid_2D_5 (15.1%) 2.37x, grid_2D_6 (2.4%, more and smaller cubes) 3.44x. On grid_2D_7/8 (100x100, about 41%
occupied, 0 blocks) JOB is 0.90x/0.89x. The speedup falls as obstacle density rises, which is the paper's
sparse-obstacle premise. 0 mismatches.

Planner (`./job_planner_2d Shanghai_0_512.map 100`): Lazy Theta* LOS time 881 -> 540 ms (1.63x) and total planning
1108 -> 745 ms (1.49x). Theta* 1.58x LOS and 1.48x total. 100/100 paths found with identical lengths. LOS is 79-86% of
the planning time with raw LOS, consistent with the paper's motivation (more than half the runtime).

## How to reproduce
```
git clone --recurse-submodules -b osrr-replication https://github.com/OpenSourceRoboticsRepos/JoeYao-bit__JumpOverBlock.git
cd JoeYao-bit__JumpOverBlock
docker build -t osrr/joeyao-bit__jumpoverblock:demo .
docker run --rm --cpus=3 osrr/joeyao-bit__jumpoverblock:demo                       # demo, about 3.5 min, [demo] RESULT: PASS
docker run --rm --cpus=3 osrr/joeyao-bit__jumpoverblock:demo ./job_bench_3d 100 10000  # all 19 3D maps, about 35 min, about 8 GB RAM
docker run --rm --cpus=3 osrr/joeyao-bit__jumpoverblock:demo ./job_bench_random 2 50 50000
docker run --rm --cpus=3 -e JOB_SHRINK=1 osrr/joeyao-bit__jumpoverblock:demo ./job_bench_random 3 50 10000
docker run --rm --cpus=3 osrr/joeyao-bit__jumpoverblock:demo ./job_planner_2d ../test/test_data/Shanghai_0_512.map 100
```
Demo size can be scaled with `-e DEMO_REPEAT=.. -e DEMO_CASES=.. -e DEMO_MAPS3D="A1 EC1" -e DEMO_PAIRS=..`.

## Limitations / notes
- Timings are single-threaded on a shared host (load average 8-13 on 16 cores, container capped at 1.5 CPUs).
  The ratios are more meaningful than the absolute times. The measured mean speedup on the 3D maps (3.9x, up to 5.3x) is
  below the paper's 5-6x. The paper's exact maps, block widths and hardware could differ, and the code at HEAD
  includes later changes (shrink-level variant, SBT).
- The upstream 3D random configs (shrink level 3) produce no blocks on 100^3 maps, so JOB is slower than raw there.
  Shrink level 1 restores 1.2-2x. The 4D random benchmark was not run.
- The random map generator's output is not identical across runs even with `srand(0)`, so collide ratios differ slightly between runs.
- GUI tests (block viewers, interactive 2D planner, SBT tests) were not built. SBT headers include `<auto_ptr.h>`.
- `TextMapLoader` fills `occ_pts_` with swapped x/y for non-square maps. The planner driver builds its own occupied list.
- CPU-only; no GPU needed.
