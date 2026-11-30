#pragma once
#include "Instance.hpp"
#include <vector>

struct Solution {
    std::vector<std::vector<int>> routes; // Mỗi tuyến có dạng {0, c1, c2, ..., 0}
    int total_cost = 0;

    void evaluate(const Instance& inst) {
        total_cost = 0;
        for (const auto& r : routes) {
            for (size_t i = 0; i + 1 < r.size(); ++i) {
                total_cost += inst.dist[r[i]][r[i + 1]];
            }
        }
    }

    bool is_feasible(const Instance& inst) const {
        std::vector<int> visited(inst.n, 0);
        for (const auto& r : routes) {
            if (r.size() < 2 || r.front() != 0 || r.back() != 0) return false;
            int load = 0;
            for (size_t i = 1; i + 1 < r.size(); ++i) {
                int u = r[i];
                if (u <= 0 || u >= inst.n) return false;
                visited[u]++;
                load += inst.demand[u];
            }
            if (load > inst.capacity) return false;
        }
        for (int u = 1; u < inst.n; ++u) {
            if (visited[u] != 1) return false;
        }
        return true;
    }
};