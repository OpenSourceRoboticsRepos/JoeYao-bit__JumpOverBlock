// Replication helper: parse the per-case LOS output file written by the upstream
// benchmark (one line per method per case: NAME s[N] t[N] time_ms visited blocks collide)
// and report mean time per single LOS check, speedup vs Raw and result agreement.
#pragma once
#include <fstream>
#include <sstream>
#include <string>
#include <vector>
#include <iostream>
#include <iomanip>
struct LosSummary { std::vector<std::string> names; std::vector<double> us; std::vector<double> visited;
                    std::vector<double> blocks; int cases = 0; int mismatches = 0; double collide_ratio = 0; };
inline LosSummary summarizeLos(const std::string& path, int N, int repeat) {
    LosSummary s; std::ifstream in(path); std::string line;
    std::vector<std::vector<std::string>> rows;
    while (std::getline(in, line)) { std::istringstream ss(line); std::vector<std::string> f; std::string x;
        while (ss >> x) f.push_back(x); if ((int)f.size() >= 2*N+5) rows.push_back(f); }
    if (rows.empty()) return s;
    for (auto& r : rows) { bool seen=false; for (auto& n : s.names) if (n==r[0]) seen=true; if (seen) break; s.names.push_back(r[0]); }
    int k = s.names.size(); s.us.assign(k,0); s.visited.assign(k,0); s.blocks.assign(k,0);
    s.cases = rows.size()/k; int coll = 0;
    for (int c=0; c<s.cases; c++) {
        int ref = -1;
        for (int m=0; m<k; m++) { auto& r = rows[c*k+m];
            s.us[m] += atof(r[1+2*N].c_str()); s.visited[m] += atof(r[2+2*N].c_str()); s.blocks[m] += atof(r[3+2*N].c_str());
            int col = atoi(r[4+2*N].c_str()); if (m==0) { ref = col; coll += col; } else if (col != ref) s.mismatches++; }
    }
    for (int m=0; m<k; m++) { s.us[m] = s.us[m]*1e3/repeat/s.cases; s.visited[m] /= s.cases; s.blocks[m] /= s.cases; }
    s.collide_ratio = 100.0*coll/s.cases;
    return s;
}
inline void printLos(const std::string& map, const LosSummary& s, double occ_pct = -1) {
    std::cout << std::fixed << std::setprecision(3) << "[summary] " << map << " cases=" << s.cases;
    if (occ_pct >= 0) std::cout << " occ=" << occ_pct << "%";
    std::cout << " collide=" << std::setprecision(1) << s.collide_ratio << "%";
    for (size_t m=0; m<s.names.size(); m++)
        std::cout << std::setprecision(3) << " | " << s.names[m] << " " << s.us[m] << "us/check visited=" << std::setprecision(1) << s.visited[m];
    std::cout << std::setprecision(3);
    for (size_t m=0; m+1<s.names.size(); m++) std::cout << " | Raw/" << s.names[m] << "=" << s.us.back()/s.us[m] << "x";
    std::cout << " | mismatches=" << s.mismatches << std::endl;
}
