#pragma once
#include <vector>
#include <string>
#include <fstream>
#include <sstream>
#include <cmath>
#include <stdexcept>
#include <algorithm>
#include <cctype>

inline std::string trim_str(const std::string& s) {
    std::size_t start = 0;
    while (start < s.size() && std::isspace(static_cast<unsigned char>(s[start]))) start++;
    std::size_t end = s.size();
    while (end > start && std::isspace(static_cast<unsigned char>(s[end - 1]))) end--;
    return s.substr(start, end - start);
}

struct Instance {
    std::string name;
    int n = 0;          // Tổng số đỉnh (0 là depot, 1..n-1 là khách hàng)
    int capacity = 0;   // Tải trọng tối đa Q
    std::vector<double> x, y;
    std::vector<int> demand;
    std::vector<std::vector<int>> dist;
    std::vector<std::vector<bool>> is_granular; // Ma trận lọc láng giềng gần (Slide 13)

    static Instance load_from_vrp(const std::string& filepath, int granular_k = 25) {
        std::ifstream fin(filepath);
        if (!fin.is_open()) throw std::runtime_error("Cannot open file: " + filepath);

        Instance inst;
        std::string raw_line, section;
        while (std::getline(fin, raw_line)) {
            std::string line = trim_str(raw_line);
            if (line.empty()) continue;

            if (line.find("NAME") == 0) {
                std::size_t colon = line.find(':');
                inst.name = trim_str(colon == std::string::npos ? line.substr(4) : line.substr(colon + 1));
            } else if (line.find("DIMENSION") == 0) {
                std::size_t colon = line.find(':');
                inst.n = std::stoi(trim_str(colon == std::string::npos ? line.substr(9) : line.substr(colon + 1)));
            } else if (line.find("CAPACITY") == 0) {
                std::size_t colon = line.find(':');
                inst.capacity = std::stoi(trim_str(colon == std::string::npos ? line.substr(8) : line.substr(colon + 1)));
            } else if (line == "NODE_COORD_SECTION") {
                section = "COORD";
                inst.x.resize(inst.n);
                inst.y.resize(inst.n);
            } else if (line == "DEMAND_SECTION") {
                section = "DEMAND";
                inst.demand.resize(inst.n, 0);
            } else if (line == "DEPOT_SECTION" || line == "EOF") {
                break;
            } else if (section == "COORD") {
                std::istringstream iss(line);
                int id; double cx, cy;
                if (iss >> id >> cx >> cy) {
                    if (id < 1 || id > inst.n)
                        throw std::runtime_error("Invalid node id in NODE_COORD_SECTION: " + std::to_string(id));
                    inst.x[id - 1] = cx;
                    inst.y[id - 1] = cy;
                }
            } else if (section == "DEMAND") {
                std::istringstream iss(line);
                int id, d;
                if (iss >> id >> d) {
                    if (id < 1 || id > inst.n)
                        throw std::runtime_error("Invalid node id in DEMAND_SECTION: " + std::to_string(id));
                    inst.demand[id - 1] = d;
                }
            }
        }

        if (inst.n <= 0)
            throw std::runtime_error("Invalid or missing DIMENSION in file: " + filepath);
        if (inst.capacity <= 0)
            throw std::runtime_error("Invalid or missing CAPACITY in file: " + filepath);
        if (static_cast<int>(inst.x.size()) != inst.n || static_cast<int>(inst.y.size()) != inst.n)
            throw std::runtime_error("Missing NODE_COORD_SECTION in file: " + filepath);
        if (static_cast<int>(inst.demand.size()) != inst.n)
            throw std::runtime_error("Missing DEMAND_SECTION in file: " + filepath);

        inst.dist.assign(inst.n, std::vector<int>(inst.n, 0));
        for (int i = 0; i < inst.n; ++i) {
            for (int j = i + 1; j < inst.n; ++j) {
                int d = static_cast<int>(std::lround(std::hypot(inst.x[i] - inst.x[j], inst.y[i] - inst.y[j])));
                inst.dist[i][j] = inst.dist[j][i] = d;
            }
        }

        // Xây dựng Granular Neighborhood khi n > 100 (Slide 13)
        bool use_granular = (inst.n > 100);
        inst.is_granular.assign(inst.n, std::vector<bool>(inst.n, !use_granular));
        if (use_granular) {
            for (int i = 0; i < inst.n; ++i) {
                inst.is_granular[0][i] = inst.is_granular[i][0] = true; // Luôn cho phép nối về kho
            }
            int k = std::max(0, std::min(granular_k, inst.n - 1));
            for (int u = 1; u < inst.n; ++u) {
                std::vector<std::pair<int, int>> nbrs;
                nbrs.reserve(inst.n - 2);
                for (int v = 1; v < inst.n; ++v) {
                    if (u != v) nbrs.emplace_back(inst.dist[u][v], v);
                }
                k = std::min(k, static_cast<int>(nbrs.size()));
                std::nth_element(nbrs.begin(), nbrs.begin() + k, nbrs.end());
                for (int idx = 0; idx < k; ++idx) {
                    int v = nbrs[idx].second;
                    inst.is_granular[u][v] = inst.is_granular[v][u] = true;
                }
            }
        }
        return inst;
    }
};