#pragma once
#include "../core/Solution.hpp"
#include "SavingsSolver.hpp"
#include <vector>
#include <algorithm>
#include <chrono>
#include <fstream>
#include <limits>

class ExactBnBSolver {
public:
    static Solution solve(const Instance& inst, double time_limit_sec = 30.0, const std::string& log_path = "") {
        int n = inst.n;
        Solution best_sol = solve_savings(inst); // Khởi tạo Upper Bound từ Savings
        int best_cost = best_sol.total_cost;

        std::ofstream log_file;
        if (!log_path.empty()) {
            log_file.open(log_path);
            log_file << "time_sec,best_cost\n";
            log_file << "0.0," << best_cost << "\n";
        }

        // Tính sẵn cạnh nhỏ nhất đi ra từ mỗi đỉnh làm Lower Bound
        std::vector<int> min_out(n, std::numeric_limits<int>::max());
        std::vector<std::vector<int>> sorted_nbrs(n);
        for (int i = 0; i < n; ++i) {
            for (int j = 0; j < n; ++j) {
                if (i != j) {
                    min_out[i] = std::min(min_out[i], inst.dist[i][j]);
                    if (j > 0) sorted_nbrs[i].push_back(j);
                }
            }
            std::sort(sorted_nbrs[i].begin(), sorted_nbrs[i].end(), [&](int a, int b) {
                return inst.dist[i][a] < inst.dist[i][b];
            });
        }

        int total_rem_min = 0;
        for (int u = 1; u < n; ++u) total_rem_min += min_out[u];

        std::vector<bool> visited(n, false);
        std::vector<std::vector<int>> cur_routes;
        std::vector<int> cur_route = {0};

        auto t0 = std::chrono::high_resolution_clock::now();
        long long nodes_explored = 0;
        bool timeout = false;

        auto dfs = [&](auto& self, int curr, int curr_load, int visited_cnt,
                       int curr_cost, int rem_min, int route_start, int prev_route_start) -> void {
            if (timeout) return;
            if ((++nodes_explored & 4095) == 0) {
                double elapsed = std::chrono::duration<double>(std::chrono::high_resolution_clock::now() - t0).count();
                if (elapsed >= time_limit_sec) {
                    timeout = true;
                    return;
                }
            }

            // Cắt tỉa bằng cận dưới (Bounding)
            int lb = curr_cost + rem_min + (curr != 0 ? min_out[curr] : 0);
            if (lb >= best_cost) return;

            // Hoàn thành phục vụ toàn bộ khách hàng
            if (visited_cnt == n - 1) {
                if (curr != 0) {
                    // Phá đối xứng chiều tuyến: chỉ đóng tuyến nếu đỉnh cuối >= đỉnh đầu tuyến
                    if (curr < route_start) return;
                    int final_cost = curr_cost + inst.dist[curr][0];
                    if (final_cost < best_cost) {
                        best_cost = final_cost;
                        cur_route.push_back(0);
                        cur_routes.push_back(cur_route);
                        best_sol.routes = cur_routes;
                        best_sol.total_cost = best_cost;
                        cur_routes.pop_back();
                        cur_route.pop_back();
                        if (log_file.is_open()) {
                            double elapsed = std::chrono::duration<double>(std::chrono::high_resolution_clock::now() - t0).count();
                            log_file << elapsed << "," << best_cost << "\n";
                        }
                    }
                }
                return;
            }

            // Nhánh 1: Tiếp tục đi tới khách hàng chưa thăm nxt
            for (int nxt : sorted_nbrs[curr]) {
                if (visited[nxt]) continue;
                if (curr == 0 && nxt <= prev_route_start) continue; // Phá đối xứng thứ tự các tuyến
                if (curr_load + inst.demand[nxt] > inst.capacity) continue;

                int next_cost = curr_cost + inst.dist[curr][nxt];
                if (next_cost >= best_cost) continue;

                visited[nxt] = true;
                cur_route.push_back(nxt);
                int next_start = (curr == 0) ? nxt : route_start;

                self(self, nxt, curr_load + inst.demand[nxt], visited_cnt + 1,
                     next_cost, rem_min - min_out[nxt], next_start, prev_route_start);

                cur_route.pop_back();
                visited[nxt] = false;
            }

            // Nhánh 2: Quay về kho kết thúc tuyến hiện tại để mở tuyến mới
            if (curr != 0 && curr >= route_start) {
                int return_cost = curr_cost + inst.dist[curr][0];
                if (return_cost < best_cost) {
                    cur_route.push_back(0);
                    cur_routes.push_back(cur_route);
                    std::vector<int> saved_route = std::move(cur_route);
                    cur_route = {0};

                    self(self, 0, 0, visited_cnt, return_cost, rem_min, 0, route_start);

                    cur_route = std::move(saved_route);
                    cur_routes.pop_back();
                    cur_route.pop_back();
                }
            }
        };

        dfs(dfs, 0, 0, 0, 0, total_rem_min, 0, 0);
        return best_sol;
    }
};