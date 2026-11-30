// src/solvers/SavingsSolver.hpp
#pragma once
#include "../core/Solution.hpp"
#include <algorithm>
#include <tuple>

inline Solution solve_savings(const Instance& inst) {
    int n = inst.n;
    // Khởi tạo mỗi khách hàng 1 tuyến: {0, i, 0}
    std::vector<std::vector<int>> routes(n);
    std::vector<int> load(n, 0);
    std::vector<int> route_of(n, -1);
    std::vector<bool> active(n, false);

    for (int i = 1; i < n; ++i) {
        routes[i] = {i};
        load[i] = inst.demand[i];
        route_of[i] = i;
        active[i] = true;
    }

    std::vector<std::tuple<int, int, int>> savings;
    for (int i = 1; i < n; ++i) {
        for (int j = i + 1; j < n; ++j) {
            int s = inst.dist[i][0] + inst.dist[0][j] - inst.dist[i][j];
            savings.emplace_back(s, i, j);
        }
    }
    std::sort(savings.rbegin(), savings.rend());

    for (auto [s, i, j] : savings) {
        int ri = route_of[i], rj = route_of[j];
        if (ri == rj || !active[ri] || !active[rj]) continue;
        if (load[ri] + load[rj] > inst.capacity) continue;

        // Kiểm tra i và j nằm ở đầu mút của 2 tuyến để nối
        if (routes[ri].back() == i && routes[rj].front() == j) {
            routes[ri].insert(routes[ri].end(), routes[rj].begin(), routes[rj].end());
            load[ri] += load[rj];
            for (int node : routes[rj]) route_of[node] = ri;
            active[rj] = false;
        } else if (routes[rj].back() == j && routes[ri].front() == i) {
            routes[rj].insert(routes[rj].end(), routes[ri].begin(), routes[ri].end());
            load[rj] += load[ri];
            for (int node : routes[ri]) route_of[node] = rj;
            active[ri] = false;
        }
    }

    Solution sol;
    for (int r = 1; r < n; ++r) {
        if (active[r]) {
            std::vector<int> full_route = {0};
            full_route.insert(full_route.end(), routes[r].begin(), routes[r].end());
            full_route.push_back(0);
            sol.routes.push_back(std::move(full_route));
        }
    }
    sol.evaluate(inst);
    return sol;
}