#pragma once
#include "Solution.hpp"
#include <algorithm>
#include <limits>

// Biến một Giant Tour (hoán vị khách hàng 1..n-1) thành các tuyến hợp lệ tải trọng <= Q
inline Solution split_giant_tour(const Instance& inst, const std::vector<int>& tour) {
    int m = static_cast<int>(tour.size());
    const int INF = std::numeric_limits<int>::max() / 2;
    std::vector<int> dp(m + 1, INF);
    std::vector<int> pred(m + 1, -1);
    dp[0] = 0;

    for (int i = 0; i < m; ++i) {
        int load = 0;
        int cost = 0;
        for (int j = i; j < m; ++j) {
            int u = tour[j];
            load += inst.demand[u];
            if (load > inst.capacity) break;

            if (j == i) {
                cost = inst.dist[0][u] + inst.dist[u][0];
            } else {
                int prev = tour[j - 1];
                cost = cost - inst.dist[prev][0] + inst.dist[prev][u] + inst.dist[u][0];
            }

            if (dp[i] + cost < dp[j + 1]) {
                dp[j + 1] = dp[i] + cost;
                pred[j + 1] = i;
            }
        }
    }

    Solution sol;
    int cur = m;
    while (cur > 0) {
        int prev = pred[cur];
        std::vector<int> r = {0};
        for (int k = prev; k < cur; ++k) r.push_back(tour[k]);
        r.push_back(0);
        sol.routes.push_back(std::move(r));
        cur = prev;
    }
    std::reverse(sol.routes.begin(), sol.routes.end());
    sol.total_cost = dp[m];
    return sol;
}