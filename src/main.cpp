#include "core/Instance.hpp"
#include "core/Solution.hpp"
#include "core/Feasibility.hpp"
#include "core/LocalSearch.hpp"
#include "solvers/SavingsSolver.hpp"
#include "solvers/ExactSolver.hpp"
#include "solvers/ILSSolver.hpp"
#include "solvers/TabuSearchSolver.hpp"
#include "solvers/MemeticGASolver.hpp"
#include <iostream>
#include <string>
#include <chrono>

int main(int argc, char* argv[]) {
    std::string vrp_path = "data/medium/A-n32-k5.vrp";
    std::string algo = "ils";
    std::string log_path = "";
    int seed = 1;
    double time_limit = 5.0;
    bool print_routes = false;

    for (int i = 1; i < argc; ++i) {
        std::string arg = argv[i];
        if (arg == "--instance" && i + 1 < argc) vrp_path = argv[++i];
        else if (arg == "--algo" && i + 1 < argc) algo = argv[++i];
        else if (arg == "--seed" && i + 1 < argc) seed = std::stoi(argv[++i]);
        else if (arg == "--time" && i + 1 < argc) time_limit = std::stod(argv[++i]);
        else if (arg == "--log" && i + 1 < argc) log_path = argv[++i];
        else if (arg == "--print_routes") print_routes = true;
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
    } else if (algo == "ils") {
        sol = ILSSolver::solve(inst, seed, time_limit, log_path);
    } else if (algo == "tabu") {
        sol = TabuSearchSolver::solve(inst, seed, time_limit, log_path);
    } else if (algo == "ga") {
        sol = MemeticGASolver::solve(inst, seed, time_limit, log_path);
    } else {
        std::cerr << "Unknown algorithm: " << algo << "\n";
        return 1;
    }

    auto t1 = std::chrono::high_resolution_clock::now();
    double elapsed = std::chrono::duration<double>(t1 - t0).count();

    // Format CSV: instance,algo,seed,feasible,num_routes,cost,time_sec
    std::cout << inst.name << "," << algo << "," << seed << ","
              << (sol.is_feasible(inst) ? 1 : 0) << ","
              << sol.routes.size() << "," << sol.total_cost << "," << elapsed << "\n";

    if (print_routes) {
        for (size_t r = 0; r < sol.routes.size(); ++r) {
            std::cout << "ROUTE " << r + 1 << ":";
            for (int node : sol.routes[r]) std::cout << " " << node;
            std::cout << "\n";
        }
    }
    return 0;
}