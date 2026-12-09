#pragma once
#include "../core/Solution.hpp"
#include "../core/Feasibility.hpp"
#include "../core/LocalSearch.hpp"
#include "SavingsSolver.hpp"
#include <vector>
#include <random>
#include <chrono>
#include <fstream>
#include <algorithm>

class ILSSolver {
private:
    static std::vector<int> flatten_routes(const Solution& sol) {
        std::vector<int> tour;
        for (const auto& r : sol.routes) {
            for (size_t i = 1; i + 1 < r.size(); ++i) {
                tour.push_back(r[i]);
            }
        }
        return tour;
    }

    // Phép cắt 4 cạnh Double-bridge trên Giant Tour (Slide 13)
    static std::vector<int> double_bridge_kick(const std::vector<int>& tour, std::mt19937& rng) {
        int m = static_cast<int>(tour.size());
        if (m < 4) {
            std::vector<int> res = tour;
            std::shuffle(res.begin(), res.end(), rng);
            return res;
        }
        std::uniform_int_distribution<int> dist(1, m - 1);
        int cuts[3];
        while (true) {
            cuts[0] = dist(rng);
            cuts[1] = dist(rng);
            cuts[2] = dist(rng);
            std::sort(cuts, cuts + 3);
            if (cuts[0] < cuts[1] && cuts[1] < cuts[2]) break;
        }
        int p1 = cuts[0], p2 = cuts[1], p3 = cuts[2];

        std::vector<int> res;
        res.reserve(m);
        // Nối lại theo thứ tự A + D + C + B
        res.insert(res.end(), tour.begin(), tour.begin() + p1);
        res.insert(res.end(), tour.begin() + p3, tour.end());
        res.insert(res.end(), tour.begin() + p2, tour.begin() + p3);
        res.insert(res.end(), tour.begin() + p1, tour.begin() + p2);
        return res;
    }

public:
    static Solution solve(const Instance& inst, int seed, double time_limit_sec, const std::string& log_path = "") {
        std::mt19937 rng(seed);
        auto t0 = std::chrono::high_resolution_clock::now();

        Solution cur = solve_savings(inst);
        vnd_local_search(inst, cur);
        Solution best = cur;

        std::ofstream log_file;
        if (!log_path.empty()) {
            log_file.open(log_path);
            log_file << "time_sec,best_cost\n";
            double elapsed = std::chrono::duration<double>(std::chrono::high_resolution_clock::now() - t0).count();
            log_file << elapsed << "," << best.total_cost << "\n";
        }

        int iter = 0;
        while (true) {
            double elapsed = std::chrono::duration<double>(std::chrono::high_resolution_clock::now() - t0).count();
            if (elapsed >= time_limit_sec) break;
            iter++;

            Solution cand;
            if (iter % 4 != 0 || cur.routes.size() < 2) {
                // Perturbation 1: Double-bridge trên Giant Tour + Split
                std::vector<int> tour = flatten_routes(cur);
                std::vector<int> kicked = double_bridge_kick(tour, rng);
                cand = split_giant_tour(inst, kicked);
            } else {
                // Perturbation 2: Hoán đổi ngẫu nhiên liên tuyến + Repair Operator (Slide 7)
                cand = cur;
                std::uniform_int_distribution<size_t> r_dist(0, cand.routes.size() - 1);
                for (int k = 0; k < 2; ++k) {
                    size_t r1 = r_dist(rng), r2 = r_dist(rng);
                    if (r1 != r2 && cand.routes[r1].size() > 2 && cand.routes[r2].size() > 2) {
                        std::uniform_int_distribution<size_t> i1(1, cand.routes[r1].size() - 2);
                        std::uniform_int_distribution<size_t> i2(1, cand.routes[r2].size() - 2);
                        std::swap(cand.routes[r1][i1(rng)], cand.routes[r2][i2(rng)]);
                    }
                }
                repair_solution(inst, cand);
            }

            vnd_local_search(inst, cand);

            if (cand.is_feasible(inst)) {
                if (cand.total_cost < best.total_cost) {
                    best = cand;
                    if (log_file.is_open()) {
                        double now_sec = std::chrono::duration<double>(std::chrono::high_resolution_clock::now() - t0).count();
                        log_file << now_sec << "," << best.total_cost << "\n";
                    }
                }
                // Tiêu chuẩn chấp nhận nghiệm (Accept improving or close threshold)
                if (cand.total_cost <= cur.total_cost || cand.total_cost < best.total_cost * 1.02) {
                    cur = std::move(cand);
                }
            }
        }
        return best;
    }
};