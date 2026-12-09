#include "core/Instance.hpp"
#include "core/Solution.hpp"
#include "core/Feasibility.hpp"
#include "core/LocalSearch.hpp"
#include "solvers/SavingsSolver.hpp"
#include "solvers/ExactSolver.hpp"
#include <iostream>
#include <string>
#include <chrono>

int main(int argc, char* argv[]) {
    std::string vrp_path, algo = "savings", log_path = "";
    int seed = 1;
    double time_limit = 5.0;

    for (int i = 1; i < argc; ++i) {
        std::string arg = argv[i];
        if (arg == "--instance" && i + 1 < argc) vrp_path = argv[++i];
        else if (arg == "--algo" && i + 1 < argc) algo = argv[++i];
        else if (arg == "--seed" && i + 1 < argc) seed = std::stoi(argv[++i]);
        else if (arg == "--time" && i + 1 < argc) time_limit = std::stod(argv[++i]);
        else if (arg == "--log" && i + 1 < argc) log_path = argv[++i];
    }

    if (vrp_path.empty()) {
        std::cerr << "Usage: cvrp_solver.exe --instance <path> --algo <name> [--seed 1] [--time 5.0] [--log file.csv]\n";
        return 1;
    }

    Instance inst = Instance::load_from_vrp(vrp_path);
    auto t0 = std::chrono::high_resolution_clock::now();

    Solution sol;
    if (algo == "exact") {
        sol = ExactBnBSolver::solve(inst, time_limit, log_path);
    } else if (algo == "savings") {
        sol = solve_savings(inst);
    } else if (algo == "savings_ls") {
        sol = solve_savings(inst);
        vnd_local_search(inst, sol);
    } else {
        std::cerr << "Unknown algorithm: " << algo << "\n";
        return 1;
    }

    auto t1 = std::chrono::high_resolution_clock::now();
    double elapsed = std::chrono::duration<double>(t1 - t0).count();

    std::cout << inst.name << "," << algo << "," << seed << ","
              << (sol.is_feasible(inst) ? 1 : 0) << ","
              << sol.routes.size() << "," << sol.total_cost << "," << elapsed << "\n";
    return 0;
}