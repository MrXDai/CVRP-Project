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
#include <numeric>

class MemeticGASolver {
private:
    struct Individual {
        std::vector<int> tour;
        Solution sol;
    };

    static std::vector<int> flatten_routes(const Solution& sol) {
        std::vector<int> tour;
        for (const auto& r : sol.routes) {
            for (size_t i = 1; i + 1 < r.size(); ++i) {
                tour.push_back(r[i]);
            }
        }
        return tour;
    }

    // Order Crossover (OX) - Slide 6
    static std::vector<int> order_crossover(const std::vector<int>& p1, const std::vector<int>& p2, std::mt19937& rng) {
        int m = static_cast<int>(p1.size());
        std::uniform_int_distribution<int> dist(0, m - 1);
        int l = dist(rng), r = dist(rng);
        if (l > r) std::swap(l, r);

        std::vector<int> child(m, -1);
        std::vector<bool> used(m + 2, false);
        for (int i = l; i <= r; ++i) {
            child[i] = p1[i];
            used[p1[i]] = true;
        }

        int cur = (r + 1) % m;
        for (int k = 0; k < m; ++k) {
            int gene = p2[(r + 1 + k) % m];
            if (!used[gene]) {
                child[cur] = gene;
                used[gene] = true;
                cur = (cur + 1) % m;
            }
        }
        return child;
    }

    // Edge Recombination Crossover (ERX) - Slide 6
    static std::vector<int> edge_recombination_crossover(const std::vector<int>& p1, const std::vector<int>& p2, std::mt19937& rng) {
        int m = static_cast<int>(p1.size());
        int max_id = m + 1;
        std::vector<std::vector<int>> adj(max_id);

        auto add_edges = [&](const std::vector<int>& p) {
            for (int i = 0; i < m; ++i) {
                int u = p[i];
                int left = p[(i - 1 + m) % m];
                int right = p[(i + 1) % m];
                if (std::find(adj[u].begin(), adj[u].end(), left) == adj[u].end()) adj[u].push_back(left);
                if (std::find(adj[u].begin(), adj[u].end(), right) == adj[u].end()) adj[u].push_back(right);
            }
        };
        add_edges(p1);
        add_edges(p2);

        std::vector<int> child;
        child.reserve(m);
        std::vector<bool> visited(max_id, false);
        int curr = (rng() % 2 == 0) ? p1[0] : p2[0];

        for (int step = 0; step < m; ++step) {
            child.push_back(curr);
            visited[curr] = true;

            for (int nbr : adj[curr]) {
                auto it = std::find(adj[nbr].begin(), adj[nbr].end(), curr);
                if (it != adj[nbr].end()) adj[nbr].erase(it);
            }

            if (step == m - 1) break;

            int next_node = -1;
            size_t min_deg = 999;
            for (int nbr : adj[curr]) {
                if (!visited[nbr]) {
                    if (adj[nbr].size() < min_deg || (adj[nbr].size() == min_deg && (rng() % 2 == 0))) {
                        min_deg = adj[nbr].size();
                        next_node = nbr;
                    }
                }
            }

            if (next_node == -1) {
                std::vector<int> unvisited;
                for (int u = 1; u < max_id; ++u) {
                    if (!visited[u]) unvisited.push_back(u);
                }
                std::uniform_int_distribution<size_t> u_dist(0, unvisited.size() - 1);
                next_node = unvisited[u_dist(rng)];
            }
            curr = next_node;
        }
        return child;
    }

public:
    static Solution solve(const Instance& inst, int seed, double time_limit_sec, const std::string& log_path = "") {
        std::mt19937 rng(seed);
        auto t0 = std::chrono::high_resolution_clock::now();
        int m = inst.n - 1;
        const int POP_SIZE = 30;

        std::vector<Individual> pop;
        pop.reserve(POP_SIZE);

        // Cá thể 0: Khởi tạo từ Savings + VND
        Individual ind0;
        ind0.sol = solve_savings(inst);
        vnd_local_search(inst, ind0.sol);
        ind0.tour = flatten_routes(ind0.sol);
        pop.push_back(ind0);

        Solution best = ind0.sol;

        std::ofstream log_file;
        if (!log_path.empty()) {
            log_file.open(log_path);
            log_file << "time_sec,best_cost\n";
            double elapsed = std::chrono::duration<double>(std::chrono::high_resolution_clock::now() - t0).count();
            log_file << elapsed << "," << best.total_cost << "\n";
        }

        // Khởi tạo 29 cá thể ngẫu nhiên còn lại qua Split
        std::vector<int> base_tour(m);
        std::iota(base_tour.begin(), base_tour.end(), 1);
        for (int p = 1; p < POP_SIZE; ++p) {
            Individual ind;
            ind.tour = base_tour;
            std::shuffle(ind.tour.begin(), ind.tour.end(), rng);
            ind.sol = split_giant_tour(inst, ind.tour);
            if (ind.sol.total_cost < best.total_cost && ind.sol.is_feasible(inst)) {
                best = ind.sol;
            }
            pop.push_back(std::move(ind));
        }

        std::uniform_int_distribution<int> pop_dist(0, POP_SIZE - 1);
        std::uniform_real_distribution<double> prob_dist(0.0, 1.0);

        auto select_parent = [&]() -> const Individual& {
            int a = pop_dist(rng), b = pop_dist(rng);
            return (pop[a].sol.total_cost < pop[b].sol.total_cost) ? pop[a] : pop[b];
        };

        while (true) {
            double elapsed = std::chrono::duration<double>(std::chrono::high_resolution_clock::now() - t0).count();
            if (elapsed >= time_limit_sec) break;

            const Individual& p1 = select_parent();
            const Individual& p2 = select_parent();

            // Lai ghép 50% OX / 50% ERX (Slide 6)
            Individual child;
            if (prob_dist(rng) < 0.5) {
                child.tour = order_crossover(p1.tour, p2.tour, rng);
            } else {
                child.tour = edge_recombination_crossover(p1.tour, p2.tour, rng);
            }

            // Đột biến đảo đoạn hoặc đổi chỗ (Mutation)
            if (prob_dist(rng) < 0.25 && m >= 2) {
                std::uniform_int_distribution<int> idx_dist(0, m - 1);
                int i = idx_dist(rng), j = idx_dist(rng);
                if (i > j) std::swap(i, j);
                if (prob_dist(rng) < 0.5) {
                    std::reverse(child.tour.begin() + i, child.tour.begin() + j + 1);
                } else {
                    std::swap(child.tour[i], child.tour[j]);
                }
            }

            // Giải mã Giant Tour thành các tuyến hợp lệ bằng Prins Split (Slide 7)
            child.sol = split_giant_tour(inst, child.tour);

            // Cải thiện cục bộ bằng VND Local Search (Memetic)
            double ls_prob = (inst.n <= 80) ? 0.6 : 0.35;
            if (prob_dist(rng) < ls_prob) {
                vnd_local_search(inst, child.sol);
                child.tour = flatten_routes(child.sol);
            }

            if (child.sol.is_feasible(inst) && child.sol.total_cost < best.total_cost) {
                best = child.sol;
                if (log_file.is_open()) {
                    double now_sec = std::chrono::duration<double>(std::chrono::high_resolution_clock::now() - t0).count();
                    log_file << now_sec << "," << best.total_cost << "\n";
                }
            }

            // Thay thế cá thể kém nhất nếu không trùng chi phí (duy trì đa dạng quần thể)
            int worst_idx = 0;
            bool duplicate = false;
            for (int i = 0; i < POP_SIZE; ++i) {
                if (pop[i].sol.total_cost == child.sol.total_cost) duplicate = true;
                if (pop[i].sol.total_cost > pop[worst_idx].sol.total_cost) worst_idx = i;
            }
            if (!duplicate && child.sol.total_cost < pop[worst_idx].sol.total_cost) {
                pop[worst_idx] = std::move(child);
            }
        }
        return best;
    }
};