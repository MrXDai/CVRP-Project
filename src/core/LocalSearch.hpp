#pragma once
#include "Solution.hpp"
#include <vector>
#include <algorithm>
#include <limits>

inline std::vector<int> compute_route_loads(const Instance& inst, const Solution& sol) {
    std::vector<int> loads(sol.routes.size(), 0);
    for (size_t r = 0; r < sol.routes.size(); ++r) {
        for (size_t i = 1; i + 1 < sol.routes[r].size(); ++i) {
            loads[r] += inst.demand[sol.routes[r][i]];
        }
    }
    return loads;
}

inline void cleanup_empty_routes(Solution& sol, std::vector<int>& loads) {
    for (int r = static_cast<int>(sol.routes.size()) - 1; r >= 0; --r) {
        if (sol.routes[r].size() <= 2) {
            sol.routes.erase(sol.routes.begin() + r);
            loads.erase(loads.begin() + r);
        }
    }
}

// Toán tử Repair (Slide 7): Rút khách dư ở tuyến quá tải và chèn lại vị trí chi phí thấp nhất
inline void repair_solution(const Instance& inst, Solution& sol) {
    std::vector<int> loads = compute_route_loads(inst, sol);
    std::vector<int> displaced;

    for (size_t r = 0; r < sol.routes.size(); ++r) {
        while (loads[r] > inst.capacity && sol.routes[r].size() > 2) {
            int best_idx = -1;
            int best_gain = std::numeric_limits<int>::max();
            for (size_t i = 1; i + 1 < sol.routes[r].size(); ++i) {
                int prev = sol.routes[r][i - 1], u = sol.routes[r][i], nxt = sol.routes[r][i + 1];
                int delta = inst.dist[prev][nxt] - (inst.dist[prev][u] + inst.dist[u][nxt]);
                if (delta < best_gain) {
                    best_gain = delta;
                    best_idx = static_cast<int>(i);
                }
            }
            int u = sol.routes[r][best_idx];
            loads[r] -= inst.demand[u];
            displaced.push_back(u);
            sol.routes[r].erase(sol.routes[r].begin() + best_idx);
        }
    }
    cleanup_empty_routes(sol, loads);

    // Chèn từng khách hàng dư vào vị trí hợp lệ tăng chi phí ít nhất (Best Insertion)
    for (int u : displaced) {
        int best_r = -1, best_pos = -1;
        int best_delta = std::numeric_limits<int>::max();

        for (size_t r = 0; r < sol.routes.size(); ++r) {
            if (loads[r] + inst.demand[u] > inst.capacity) continue;
            for (size_t p = 0; p + 1 < sol.routes[r].size(); ++p) {
                int a = sol.routes[r][p], b = sol.routes[r][p + 1];
                int delta = inst.dist[a][u] + inst.dist[u][b] - inst.dist[a][b];
                if (delta < best_delta) {
                    best_delta = delta;
                    best_r = static_cast<int>(r);
                    best_pos = static_cast<int>(p + 1);
                }
            }
        }

        if (best_r != -1) {
            sol.routes[best_r].insert(sol.routes[best_r].begin() + best_pos, u);
            loads[best_r] += inst.demand[u];
        } else {
            sol.routes.push_back({0, u, 0});
            loads.push_back(inst.demand[u]);
        }
    }
    sol.evaluate(inst);
}

// 1. Intra-route 2-opt
inline bool ls_two_opt(const Instance& inst, Solution& sol) {
    bool any_improved = false;
    for (auto& r : sol.routes) {
        int m = static_cast<int>(r.size());
        bool improved = true;
        while (improved) {
            improved = false;
            for (int i = 1; i < m - 2; ++i) {
                for (int j = i + 1; j < m - 1; ++j) {
                    if (!inst.is_granular[r[i - 1]][r[j]] && !inst.is_granular[r[i]][r[j + 1]]) continue;
                    int delta = (inst.dist[r[i - 1]][r[j]] + inst.dist[r[i]][r[j + 1]])
                              - (inst.dist[r[i - 1]][r[i]] + inst.dist[r[j]][r[j + 1]]);
                    if (delta < 0) {
                        std::reverse(r.begin() + i, r.begin() + j + 1);
                        sol.total_cost += delta;
                        improved = true;
                        any_improved = true;
                    }
                }
            }
        }
    }
    return any_improved;
}

// 2. Intra-route Or-opt (di dời chuỗi con độ dài len = 1 hoặc 2 trong cùng tuyến)
inline bool ls_or_opt(const Instance& inst, Solution& sol) {
    bool any_improved = false;
    for (auto& r : sol.routes) {
        bool improved = true;
        while (improved) {
            improved = false;
            int m = static_cast<int>(r.size());
            for (int len : {1, 2}) {
                for (int i = 1; i + len - 1 < m - 1 && !improved; ++i) {
                    int prev_i = r[i - 1], first = r[i], last = r[i + len - 1], next_i = r[i + len];
                    int rem_delta = inst.dist[prev_i][next_i] - (inst.dist[prev_i][first] + inst.dist[last][next_i]);

                    for (int p = 0; p < m - 1; ++p) {
                        if (p >= i - 1 && p <= i + len - 1) continue;
                        int a = r[p], b = r[p + 1];
                        if (!inst.is_granular[a][first] && !inst.is_granular[last][b]) continue;
                        int ins_delta = (inst.dist[a][first] + inst.dist[last][b]) - inst.dist[a][b];

                        if (rem_delta + ins_delta < 0) {
                            std::vector<int> seg(r.begin() + i, r.begin() + i + len);
                            r.erase(r.begin() + i, r.begin() + i + len);
                            int insert_pos = (p < i) ? (p + 1) : (p + 1 - len);
                            r.insert(r.begin() + insert_pos, seg.begin(), seg.end());
                            sol.total_cost += (rem_delta + ins_delta);
                            improved = true;
                            any_improved = true;
                            break;
                        }
                    }
                }
            }
        }
    }
    return any_improved;
}

// 3. Inter-route Relocate
inline bool ls_relocate(const Instance& inst, Solution& sol, std::vector<int>& loads) {
    bool any_improved = false;
    bool improved = true;
    while (improved) {
        improved = false;
        for (size_t r1 = 0; r1 < sol.routes.size() && !improved; ++r1) {
            for (size_t i = 1; i + 1 < sol.routes[r1].size() && !improved; ++i) {
                int u = sol.routes[r1][i];
                int prev_u = sol.routes[r1][i - 1], next_u = sol.routes[r1][i + 1];
                int rem_delta = inst.dist[prev_u][next_u] - (inst.dist[prev_u][u] + inst.dist[u][next_u]);

                for (size_t r2 = 0; r2 < sol.routes.size() && !improved; ++r2) {
                    if (r1 == r2 || loads[r2] + inst.demand[u] > inst.capacity) continue;
                    for (size_t p = 0; p + 1 < sol.routes[r2].size(); ++p) {
                        int a = sol.routes[r2][p], b = sol.routes[r2][p + 1];
                        if (!inst.is_granular[a][u] && !inst.is_granular[u][b]) continue;
                        int ins_delta = (inst.dist[a][u] + inst.dist[u][b]) - inst.dist[a][b];

                        if (rem_delta + ins_delta < 0) {
                            sol.routes[r1].erase(sol.routes[r1].begin() + i);
                            sol.routes[r2].insert(sol.routes[r2].begin() + p + 1, u);
                            loads[r1] -= inst.demand[u];
                            loads[r2] += inst.demand[u];
                            sol.total_cost += (rem_delta + ins_delta);
                            cleanup_empty_routes(sol, loads);
                            improved = true;
                            any_improved = true;
                            break;
                        }
                    }
                }
            }
        }
    }
    return any_improved;
}

// 4. Inter-route Swap
inline bool ls_swap(const Instance& inst, Solution& sol, std::vector<int>& loads) {
    bool any_improved = false;
    bool improved = true;
    while (improved) {
        improved = false;
        for (size_t r1 = 0; r1 < sol.routes.size() && !improved; ++r1) {
            for (size_t r2 = r1 + 1; r2 < sol.routes.size() && !improved; ++r2) {
                for (size_t i = 1; i + 1 < sol.routes[r1].size() && !improved; ++i) {
                    int u = sol.routes[r1][i];
                    for (size_t j = 1; j + 1 < sol.routes[r2].size(); ++j) {
                        int v = sol.routes[r2][j];
                        int new_l1 = loads[r1] - inst.demand[u] + inst.demand[v];
                        int new_l2 = loads[r2] - inst.demand[v] + inst.demand[u];
                        if (new_l1 > inst.capacity || new_l2 > inst.capacity) continue;

                        int a1 = sol.routes[r1][i - 1], b1 = sol.routes[r1][i + 1];
                        int a2 = sol.routes[r2][j - 1], b2 = sol.routes[r2][j + 1];
                        if (!inst.is_granular[a1][v] && !inst.is_granular[a2][u]) continue;

                        int delta = (inst.dist[a1][v] + inst.dist[v][b1] - inst.dist[a1][u] - inst.dist[u][b1])
                                  + (inst.dist[a2][u] + inst.dist[u][b2] - inst.dist[a2][v] - inst.dist[v][b2]);
                        if (delta < 0) {
                            sol.routes[r1][i] = v;
                            sol.routes[r2][j] = u;
                            loads[r1] = new_l1;
                            loads[r2] = new_l2;
                            sol.total_cost += delta;
                            improved = true;
                            any_improved = true;
                            break;
                        }
                    }
                }
            }
        }
    }
    return any_improved;
}

// Vòng lặp Variable Neighborhood Descent (VND) kết hợp đủ 4 toán tử (Slide 6)
inline void vnd_local_search(const Instance& inst, Solution& sol) {
    std::vector<int> loads = compute_route_loads(inst, sol);
    bool improved = true;
    while (improved) {
        improved = false;
        if (ls_two_opt(inst, sol)) improved = true;
        if (ls_or_opt(inst, sol)) improved = true;
        if (ls_relocate(inst, sol, loads)) improved = true;
        if (ls_swap(inst, sol, loads)) improved = true;
    }
}