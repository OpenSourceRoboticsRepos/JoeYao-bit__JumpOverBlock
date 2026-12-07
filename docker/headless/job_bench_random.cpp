// Replication driver: the upstream benchmark test/test_massive_los_check_with_random_map.cpp
// (random cubic-obstacle maps of increasing density in 2D/3D/4D, JOB vs raw LOS) with its main()
// renamed so dimension/repeat/cases/map subset can be chosen on the command line.
// env JOB_SHRINK=<k> overrides the configs' shrink level (minimum block width 2^k).
// usage: job_bench_random <dim 2|3|4> <repeat=50> <cases=50000> [map_name ...]  (run from <repo>/build)
#define main job_upstream_main
#include "test/test_massive_los_check_with_random_map.cpp"
#undef main
#include "los_summary.h"
#include <set>
template <Dimension N>
int runAll(const RandomMapTestConfigs<N>& cfgs, int repeat, int cases, const std::set<std::string>& want) {
    int mis = 0, n = 0;
    for (auto config : cfgs) {
        if (!want.empty() && !want.count(config.name_)) continue;
        if (getenv("JOB_SHRINK")) config.shrink_level_ = atoi(getenv("JOB_SHRINK"));   // optional override
        std::cout << config.name_ << ":" << std::endl;
        srand(0);
        SingleMapLOSCheckRandomMap<N>(config.dim_, config.cubic_half_width_, config.cubic_number_,
                                      config.random_file_path_, config.block_file_path_, config.test_data_path_,
                                      config.min_block_width_, config.shrink_level_, repeat, cases);
        SingleMapLosTestDataAnalysis<N>(config.test_data_path_);
        auto s = summarizeLos(config.test_data_path_, N, repeat);
        printLos(config.name_, s); mis += s.mismatches; n++;
    }
    std::cout << "[demo] dim=" << N << " maps=" << n << " total_mismatches=" << mis << std::endl;
    return (n > 0 && mis == 0) ? 0 : 1;
}
int main(int argc, char** argv) {
    int dim = argc > 1 ? atoi(argv[1]) : 2, repeat = argc > 2 ? atoi(argv[2]) : 50, cases = argc > 3 ? atoi(argv[3]) : 50000;
    std::set<std::string> want; for (int i = 4; i < argc; i++) want.insert(argv[i]);
    if (dim == 2) return runAll<2>(random_maps_2d, repeat, cases, want);
    if (dim == 3) return runAll<3>(random_maps_3d, repeat, cases, want);
    return runAll<4>(random_maps_4d, repeat, cases, want);
}
