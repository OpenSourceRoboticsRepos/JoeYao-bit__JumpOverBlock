#!/bin/bash
# Headless JOB demo: runs reduced versions of the upstream LOS benchmarks and a planner check.
# PASS = every benchmark ran and JOB gave the same LOS result as raw LOS on every checked line,
#        and Lazy Theta*/Theta* found identical-length paths with JOB and raw LOS.
cd /job/build
REPEAT=${DEMO_REPEAT:-20}; CASES=${DEMO_CASES:-2000}; PAIRS=${DEMO_PAIRS:-30}
MAPS3D=${DEMO_MAPS3D:-"Simple Complex A1 DB1"}
echo "[demo] uptime: $(uptime)"; echo "[demo] nproc: $(nproc)"
rc=0
echo "[demo] === 3D Moving AI voxel maps: JOB vs JOB(OctoMap blocks) vs raw LOS, repeat=$REPEAT cases=$CASES ==="
./job_bench_3d $REPEAT $CASES $MAPS3D | tee /tmp/b3d.log | grep -E '^\[summary\]|^\[demo\]|detect .* block|not the same' || true
[ ${PIPESTATUS[0]} -eq 0 ] || rc=1
echo "[demo] === random 2D maps 500x500 (grid_2D_1..8, increasing obstacle count): JOB vs raw LOS ==="
./job_bench_random 2 $REPEAT $((CASES*5)) | tee /tmp/b2r.log | grep -E '^\[summary\]|^\[demo\]|occ ratio|not the same' || true
[ ${PIPESTATUS[0]} -eq 0 ] || rc=1
echo "[demo] === random 3D maps 100^3 (grid_3D_1..8): JOB vs raw LOS ==="
./job_bench_random 3 $REPEAT $CASES | tee /tmp/b3r.log | grep -E '^\[summary\]|^\[demo\]|occ ratio|not the same' || true
[ ${PIPESTATUS[0]} -eq 0 ] || rc=1
echo "[demo] === Lazy Theta* / Theta* on Moving AI Shanghai_0_512.map with raw LOS vs JOB ==="
./job_planner_2d ../test/test_data/Shanghai_0_512.map $PAIRS | grep -E '^\[planner\]' || true
[ ${PIPESTATUS[0]} -eq 0 ] || rc=1
echo "[demo] uptime: $(uptime)"
[ $rc -eq 0 ] && echo "[demo] RESULT: PASS" || echo "[demo] RESULT: FAIL"
exit $rc
