// Replication driver (headless replacement for the GUI test/test_2D_planner.cpp):
// Lazy Theta* and Theta* (third_party/LazyThetaStar) on a Moving AI 2D grid map, using either
// the raw LOS check (freeNav LineCrossObstacle) or JOB (SurfaceProcessorSparseWithJumpBlockGreedyShrink<2>)
// as the line-of-sight function. Reports total planning time, LOS time, #LOS calls and path lengths.
// usage: job_planner_2d <map.map> <pairs=50> <shrink_level=3>
#include <chrono>
#include <random>
#include "freeNav-base/dependencies/2d_grid/text_map_loader.h"
#include "algorithm/surface_process_jump_block.h"
#include "third_party/LazyThetaStar/utility.hpp"
#include "third_party/LazyThetaStar/pathfinding.hpp"
using namespace freeNav; using namespace freeNav::JOB;
using Clock = std::chrono::steady_clock;
static bool occ_char(const char& c) { return !(c == '.' || c == 'G' || c == 'S'); }

struct Adaptor : public LazyThetaStar::PathfinderAdaptor {
    int W, H; IS_OCCUPIED_FUNC<2> isoc; std::function<bool(const Pointi<2>&, const Pointi<2>&)> collide;
    mutable long calls = 0; mutable double los_us = 0;
    Pointi<2> pt(int id) const { Pointi<2> p; p[0] = id % W; p[1] = id / W; return p; }
    size_t getNodeCount() const override { return (size_t)W * H; }
    LazyThetaStar::Cost distance(int a, int b) const override {
        auto p = pt(a), q = pt(b); return std::hypot(float(p[0]-q[0]), float(p[1]-q[1])); }
    bool lineOfSight(int a, int b) const override {
        // freeNav's LineCrossObstacle (and JOB) report a degenerate line a==b as blocked, which makes
        // Lazy Theta* fail at its first check (parent(start)==start): treat it as visible here.
        if (a == b) return true;
        auto t0 = Clock::now(); bool free_ = !collide(pt(a), pt(b));
        los_us += std::chrono::duration<double, std::micro>(Clock::now() - t0).count(); calls++; return free_; }
    std::vector<std::pair<int, LazyThetaStar::Cost>> getNodeNeighbors(int id) const override {
        std::vector<std::pair<int, LazyThetaStar::Cost>> r; auto p = pt(id);
        const int d[4][2] = {{-1,0},{1,0},{0,-1},{0,1}};
        for (auto& o : d) { Pointi<2> q; q[0] = p[0]+o[0]; q[1] = p[1]+o[1];
            if (!isoc(q)) r.push_back({q[1]*W + q[0], 1.f}); }
        return r; }
};

static double pathLen(const std::vector<int>& path, const Adaptor& a) {
    double L = 0; for (size_t i = 1; i < path.size(); i++) L += a.distance(path[i-1], path[i]); return L; }

int main(int argc, char** argv) {
    std::string map = argc > 1 ? argv[1] : "../test/test_data/Shanghai_0_512.map";
    int pairs = argc > 2 ? atoi(argv[2]) : 50, shrink = argc > 3 ? atoi(argv[3]) : 3;
    TextMapLoader loader(map, occ_char);
    auto dim = loader.getDimensionInfo(); int W = dim[0], H = dim[1];
    IS_OCCUPIED_FUNC<2> isoc = [&](const Pointi<2>& p) { return loader.isOccupied(p); };
    SET_OCCUPIED_FUNC<2> setocc = [&](const Pointi<2>& p) { loader.setOccupied(p); };
    Pointis<2> occ; IdSet occ_ids; std::vector<int> free_ids;
    for (int y = 0; y < H; y++) for (int x = 0; x < W; x++) { Pointi<2> p; p[0] = x; p[1] = y;
        if (isoc(p)) { occ.push_back(p); occ_ids.insert(PointiToId<2>(p, dim)); } else free_ids.push_back(y*W + x); }
    std::cout << "[planner] map " << map << " " << W << "x" << H << " occupied " << 100.0*occ.size()/(W*H) << "%" << std::endl;
    auto t0 = Clock::now();
    SurfaceProcessorSparseWithJumpBlockGreedyShrink<2> job(dim, isoc, setocc, occ, occ_ids, shrink, "", true);
    std::cout << "[planner] JOB preprocessing " << std::chrono::duration<double, std::milli>(Clock::now()-t0).count() << " ms" << std::endl;
    Pointis<1> nb = GetNeightborOffsetGrids<1>();
    auto raw = [&](const Pointi<2>& a, const Pointi<2>& b) { return LineCrossObstacle<2>(a, b, isoc, nb); };
    auto jb  = [&](const Pointi<2>& a, const Pointi<2>& b) { return job.lineCrossObstacle(a, b); };
    std::mt19937 rng(0); std::uniform_int_distribution<int> U(0, free_ids.size()-1);
    std::vector<std::pair<int,int>> qs; for (int i = 0; i < pairs; i++) qs.push_back({free_ids[U(rng)], free_ids[U(rng)]});
    int bad = 0;
    for (int alg = 0; alg < 2; alg++) {
        const char* an = alg == 0 ? "LazyThetaStar" : "ThetaStar";
        double tot[2] = {0,0}, los[2] = {0,0}, len[2] = {0,0}; long calls[2] = {0,0}; int found[2] = {0,0}; int lendiff = 0;
        for (auto& q : qs) {
            double L[2];
            for (int m = 0; m < 2; m++) {
                Adaptor a; a.W = W; a.H = H; a.isoc = isoc;
                if (m == 0) a.collide = raw; else a.collide = jb;
                std::unique_ptr<LazyThetaStar::LazyThetaStar> pf(alg == 0 ? new LazyThetaStar::LazyThetaStar(a, 1.f)
                                                                         : new LazyThetaStar::ThetaStar(a, 1.f));
                auto s = Clock::now(); auto path = pf->search(q.first, q.second);
                tot[m] += std::chrono::duration<double, std::milli>(Clock::now()-s).count();
                los[m] += a.los_us/1e3; calls[m] += a.calls; L[m] = path.empty() ? -1 : pathLen(path, a);
                if (!path.empty()) { found[m]++; len[m] += L[m]; }
            }
            if (std::fabs(L[0]-L[1]) > 1e-3) lendiff++;
        }
        bad += lendiff;
        for (int m = 0; m < 2; m++)
            std::cout << "[planner] " << an << " with " << (m ? "JOB" : "RawLOS") << ": pairs=" << qs.size() << " found=" << found[m]
                      << " total=" << tot[m] << "ms LOS=" << los[m] << "ms (" << 100*los[m]/tot[m] << "%) LOS_calls=" << calls[m]
                      << " us/LOS=" << 1e3*los[m]/std::max(1L,calls[m]) << " sum_len=" << len[m] << std::endl;
        std::cout << "[planner] " << an << ": LOS time Raw/JOB=" << los[0]/los[1] << "x, planning time Raw/JOB=" << tot[0]/tot[1]
                  << "x, pairs with different path length=" << lendiff << std::endl;
    }
    std::cout << "[planner] RESULT: " << (bad == 0 ? "PASS" : "FAIL") << std::endl;
    return bad == 0 ? 0 : 1;
}
