#pragma once
#include <vector>
#include <string>
#include <fstream>
#include <sstream>
#include <cmath>
#include <stdexcept>

struct Instance {
    std::string name;
    int n = 0;          // Tổng số đỉnh (0 là depot, 1..n-1 là khách hàng)
    int capacity = 0;   // Tải trọng tối đa Q
    std::vector<double> x, y;
    std::vector<int> demand;
    std::vector<std::vector<int>> dist;

    static Instance load_from_vrp(const std::string& filepath) {
        std::ifstream fin(filepath);
        if (!fin.is_open()) throw std::runtime_error("Cannot open file: " + filepath);

        Instance inst;
        std::string line, section;
        while (std::getline(fin, line)) {
            if (line.empty()) continue;
            if (line.find("NAME") == 0) {
                inst.name = line.substr(line.find(':') + 1);
            } else if (line.find("DIMENSION") == 0) {
                inst.n = std::stoi(line.substr(line.find(':') + 1));
            } else if (line.find("CAPACITY") == 0) {
                inst.capacity = std::stoi(line.substr(line.find(':') + 1));
            } else if (line.find("NODE_COORD_SECTION") == 0) {
                section = "COORD";
                inst.x.resize(inst.n);
                inst.y.resize(inst.n);
            } else if (line.find("DEMAND_SECTION") == 0) {
                section = "DEMAND";
                inst.demand.resize(inst.n, 0);
            } else if (line.find("DEPOT_SECTION") == 0 || line.find("EOF") == 0) {
                break;
            } else if (section == "COORD") {
                std::istringstream iss(line);
                int id; double cx, cy;
                if (iss >> id >> cx >> cy) {
                    inst.x[id - 1] = cx;
                    inst.y[id - 1] = cy;
                }
            } else if (section == "DEMAND") {
                std::istringstream iss(line);
                int id, d;
                if (iss >> id >> d) {
                    inst.demand[id - 1] = d;
                }
            }
        }

        inst.dist.assign(inst.n, std::vector<int>(inst.n, 0));
        for (int i = 0; i < inst.n; ++i) {
            for (int j = i + 1; j < inst.n; ++j) {
                int d = static_cast<int>(std::lround(std::hypot(inst.x[i] - inst.x[j], inst.y[i] - inst.y[j])));
                inst.dist[i][j] = inst.dist[j][i] = d;
            }
        }
        return inst;
    }
};