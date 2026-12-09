#pragma once
#include "../core/Solution.hpp"
#include "../core/LocalSearch.hpp"
#include "SavingsSolver.hpp"
#include <vector>
#include <random>
#include <chrono>
#include <fstream>
#include <cmath>
#include <algorithm>
#include <limits>

class TabuSearchSolver {
public:
    static Solution solve(const Instance& inst, int seed, double time_limit_sec, const std::string& log_path = "") {
        std::mt19937 rng(seed);
        auto t0 = std::chrono::high_resolution_clock::now();
        int n = inst.n;

        Solution cur = solve_savings(inst);
        vnd_local_search(inst, cur);
        Solution best = cur;
        std::vector<int> loads = compute_route_loads(inst, cur);

        std::ofstream log_file;
        if (!log_path.empty()) {
            log_file.open(log_path);
            log_file << "time_sec,best_cost\n";
            double elapsed = std::chrono::duration<double>(std::chrono::high_resolution_clock::now() - t0).count();
            log_file << elapsed << "," << best.total_cost << "\n";
        }

        // 1. Bảng cấm theo cặp (khách hàng u, chỉ số tuyến r) -> chặn nhảy qua lại giữa 2 tuyến
        std::vector<std::vector<int>> tabu_until(n, std::vector<int>(n + 2, 0));
        // 2. Bộ nhớ dài hạn đếm tần suất di chuyển của từng khách hàng (Diversification)
        std::vector<int> move_freq(n, 0);

        int min_tenure = std::max(5, static_cast<int>(0.5 * std::sqrt(n)));
        int max_tenure = std::max(12, static_cast<int>(1.5 * std::sqrt(n)));
        std::uniform_int_distribution<int> tenure_dist(min_tenure, max_tenure);

        // Hệ số phạt quá tải cân bằng với độ dài cạnh (Slide 7)
        double penalty_alpha = 5.0;
        int feas_streak = 0, infeas_streak = 0;
        int stagnant_iters = 0;

        auto calc_overload = [&](const std::vector<int>& r_loads) {
            int ov = 0;
            for (int l : r_loads) {
                if (l > inst.capacity) ov += (l - inst.capacity);
            }
            return ov;
        };

        int cur_overload = calc_overload(loads);
        int iter = 0;

        while (true) {
            double elapsed = std::chrono::duration<double>(std::chrono::high_resolution_clock::now() - t0).count();
            if (elapsed >= time_limit_sec) break;
            iter++;

            // Nếu trì trệ quá 400 vòng lặp không phá kỷ lục -> Perturbation nhẹ để thoát bồn cực trị
            if (stagnant_iters >= 400 && cur.routes.size() >= 2) {
                std::uniform_int_distribution<size_t> r_dist(0, cur.routes.size() - 1);
                for (int k = 0; k < 2; ++k) {
                    size_t r1 = r_dist(rng), r2 = r_dist(rng);
                    if (r1 != r2 && cur.routes[r1].size() > 2 && cur.routes[r2].size() > 2) {
                        std::uniform_int_distribution<size_t> i1(1, cur.routes[r1].size() - 2);
                        std::uniform_int_distribution<size_t> i2(1, cur.routes[r2].size() - 2);
                        std::swap(cur.routes[r1][i1(rng)], cur.routes[r2][i2(rng)]);
                    }
                }
                repair_solution(inst, cur);
                vnd_local_search(inst, cur);
                loads = compute_route_loads(inst, cur);
                cur_overload = calc_overload(loads);
                std::fill(move_freq.begin(), move_freq.end(), 0);
                stagnant_iters = 0;

                if (cur.total_cost < best.total_cost && cur.is_feasible(inst)) {
                    best = cur;
                    if (log_file.is_open()) {
                        double now_sec = std::chrono::duration<double>(std::chrono::high_resolution_clock::now() - t0).count();
                        log_file << now_sec << "," << best.total_cost << "\n";
                    }
                }
                continue;
            }

            int best_type = -1; // 0: Relocate, 1: Swap
            int b_r1 = -1, b_i = -1, b_r2 = -1, b_p = -1;
            int b_delta_dist = 0;
            double best_eval = std::numeric_limits<double>::max();
            double div_weight = 0.02 * cur.total_cost / std::max(1, iter);

            // 1. Duyệt láng giềng Relocate (chuyển u từ r1 sang r2)
            for (size_t r1 = 0; r1 < cur.routes.size(); ++r1) {
                for (size_t i = 1; i + 1 < cur.routes[r1].size(); ++i) {
                    int u = cur.routes[r1][i];
                    int prev_u = cur.routes[r1][i - 1], next_u = cur.routes[r1][i + 1];
                    int rem_delta = inst.dist[prev_u][next_u] - (inst.dist[prev_u][u] + inst.dist[u][next_u]);
                    int ov_r1_old = std::max(0, loads[r1] - inst.capacity);
                    int ov_r1_new = std::max(0, loads[r1] - inst.demand[u] - inst.capacity);

                    for (size_t r2 = 0; r2 < cur.routes.size(); ++r2) {
                        if (r1 == r2) continue;
                        int ov_r2_old = std::max(0, loads[r2] - inst.capacity);
                        int ov_r2_new = std::max(0, loads[r2] + inst.demand[u] - inst.capacity);
                        int new_ov = cur_overload - ov_r1_old - ov_r2_old + ov_r1_new + ov_r2_new;

                        bool is_tabu = (iter < tabu_until[u][r2]);

                        for (size_t p = 0; p + 1 < cur.routes[r2].size(); ++p) {
                            int a = cur.routes[r2][p], b = cur.routes[r2][p + 1];
                            if (!inst.is_granular[a][u] && !inst.is_granular[u][b]) continue;

                            int delta_d = rem_delta + (inst.dist[a][u] + inst.dist[u][b] - inst.dist[a][b]);
                            int cand_cost = cur.total_cost + delta_d;
                            bool aspiration = (new_ov == 0 && cand_cost < best.total_cost);

                            if (!is_tabu || aspiration) {
                                double div_pen = (delta_d >= 0) ? (div_weight * move_freq[u]) : 0.0;
                                double eval = cand_cost + penalty_alpha * new_ov + div_pen;
                                if (eval < best_eval) {
                                    best_eval = eval;
                                    best_type = 0;
                                    b_r1 = static_cast<int>(r1); b_i = static_cast<int>(i);
                                    b_r2 = static_cast<int>(r2); b_p = static_cast<int>(p);
                                    b_delta_dist = delta_d;
                                }
                            }
                        }
                    }
                }
            }

            // 2. Duyệt láng giềng Swap giữa 2 tuyến r1 và r2
            for (size_t r1 = 0; r1 < cur.routes.size(); ++r1) {
                for (size_t r2 = r1 + 1; r2 < cur.routes.size(); ++r2) {
                    int ov_old = std::max(0, loads[r1] - inst.capacity) + std::max(0, loads[r2] - inst.capacity);
                    for (size_t i = 1; i + 1 < cur.routes[r1].size(); ++i) {
                        int u = cur.routes[r1][i];
                        int a1 = cur.routes[r1][i - 1], b1 = cur.routes[r1][i + 1];
                        for (size_t j = 1; j + 1 < cur.routes[r2].size(); ++j) {
                            int v = cur.routes[r2][j];
                            int a2 = cur.routes[r2][j - 1], b2 = cur.routes[r2][j + 1];
                            if (!inst.is_granular[a1][v] && !inst.is_granular[a2][u]) continue;

                            int nl1 = loads[r1] - inst.demand[u] + inst.demand[v];
                            int nl2 = loads[r2] - inst.demand[v] + inst.demand[u];
                            int new_ov = cur_overload - ov_old
                                       + std::max(0, nl1 - inst.capacity) + std::max(0, nl2 - inst.capacity);

                            int delta_d = (inst.dist[a1][v] + inst.dist[v][b1] - inst.dist[a1][u] - inst.dist[u][b1])
                                        + (inst.dist[a2][u] + inst.dist[u][b2] - inst.dist[a2][v] - inst.dist[v][b2]);
                            int cand_cost = cur.total_cost + delta_d;

                            bool is_tabu = (iter < tabu_until[u][r2] || iter < tabu_until[v][r1]);
                            bool aspiration = (new_ov == 0 && cand_cost < best.total_cost);

                            if (!is_tabu || aspiration) {
                                double div_pen = (delta_d >= 0) ? (div_weight * (move_freq[u] + move_freq[v])) : 0.0;
                                double eval = cand_cost + penalty_alpha * new_ov + div_pen;
                                if (eval < best_eval) {
                                    best_eval = eval;
                                    best_type = 1;
                                    b_r1 = static_cast<int>(r1); b_i = static_cast<int>(i);
                                    b_r2 = static_cast<int>(r2); b_p = static_cast<int>(j);
                                    b_delta_dist = delta_d;
                                }
                            }
                        }
                    }
                }
            }

            if (best_type == -1) break;

            int tenure = tenure_dist(rng);
            if (best_type == 0) {
                int u = cur.routes[b_r1][b_i];
                tabu_until[u][b_r1] = iter + tenure; // Cấm u quay lại tuyến r1
                move_freq[u]++;

                cur.routes[b_r1].erase(cur.routes[b_r1].begin() + b_i);
                cur.routes[b_r2].insert(cur.routes[b_r2].begin() + b_p + 1, u);
                loads[b_r1] -= inst.demand[u];
                loads[b_r2] += inst.demand[u];
                cur.total_cost += b_delta_dist;
                cleanup_empty_routes(cur, loads);
            } else {
                int u = cur.routes[b_r1][b_i];
                int v = cur.routes[b_r2][b_p];
                tabu_until[u][b_r1] = iter + tenure;
                tabu_until[v][b_r2] = iter + tenure;
                move_freq[u]++;
                move_freq[v]++;

                cur.routes[b_r1][b_i] = v;
                cur.routes[b_r2][b_p] = u;
                loads[b_r1] = loads[b_r1] - inst.demand[u] + inst.demand[v];
                loads[b_r2] = loads[b_r2] - inst.demand[v] + inst.demand[u];
                cur.total_cost += b_delta_dist;
            }

            // Tối ưu nội tuyến bằng 2-opt và Or-opt
            ls_two_opt(inst, cur);
            ls_or_opt(inst, cur);
            cur_overload = calc_overload(loads);

            if (cur_overload == 0) {
                feas_streak++;
                infeas_streak = 0;
                if (feas_streak >= 5) {
                    penalty_alpha = std::max(1.0, penalty_alpha * 0.85);
                    feas_streak = 0;
                }
                if (cur.total_cost < best.total_cost && cur.is_feasible(inst)) {
                    best = cur;
                    stagnant_iters = 0;
                    if (log_file.is_open()) {
                        double now_sec = std::chrono::duration<double>(std::chrono::high_resolution_clock::now() - t0).count();
                        log_file << now_sec << "," << best.total_cost << "\n";
                    }
                } else {
                    stagnant_iters++;
                }
            } else {
                infeas_streak++;
                feas_streak = 0;
                stagnant_iters++;
                if (infeas_streak >= 5) {
                    penalty_alpha = std::min(50.0, penalty_alpha * 1.25);
                    infeas_streak = 0;
                }
            }
        }
        return best;
    }
};