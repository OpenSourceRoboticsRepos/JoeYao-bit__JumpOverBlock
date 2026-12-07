// Replication driver: the upstream 3D benchmark test/test_massive_los_check_with_jump_block.cpp
// (Moving AI 3D voxel maps, JOB vs JOB-on-OctoMap-blocks vs raw LOS), with its main()
// renamed so that repeat/cases/map subset can be chosen on the command line.
// usage: job_bench_3d <repeat=100> <cases=10000> [map_name ...]   (run from <repo>/build)
#define main job_upstream_main
#include "test/test_massive_los_check_with_jump_block.cpp"
#undef main
#include "los_summary.h"
#include <set>
int main(int argc, char** argv) {
    int repeat = argc > 1 ? atoi(argv[1]) : 100, cases = argc > 2 ? atoi(argv[2]) : 10000;
    std::set<std::string> want; for (int i = 3; i < argc; i++) want.insert(argv[i]);
    int total_mis = 0, n = 0;
    for (auto config : configs) {
        if (!want.empty() && !want.count(config.at("map_name"))) continue;
        config.find("minimum_block_width")->second = "3";   // as in upstream main()
        srand(0);
        SingleMapLOSCheck3DTextMap(config, repeat, cases);
        std::cout << config.at("map_name") << ":" << std::endl;
        SingleMapLosTestDataAnalysis<3>(config.at("los_output_path"));
        auto s = summarizeLos(config.at("los_output_path"), 3, repeat);
        printLos(config.at("map_name"), s); total_mis += s.mismatches; n++;
    }
    std::cout << "[demo] maps=" << n << " total_mismatches=" << total_mis << std::endl;
    return (n > 0 && total_mis == 0) ? 0 : 1;
}
