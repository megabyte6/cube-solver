// Command-line front end for the two-phase solver.
//
//   twophase [--tables DIR] <cubestring> [max_length] [timeout]
//   twophase [--tables DIR] --to <goalstring> <cubestring> [max_length] [timeout]
//   twophase [--tables DIR] --random N [--timeout T] [--max-length L]   performance test
//   twophase [--tables DIR] --generate                                    build tables only
//   twophase --random-cube                                                 print a random cube
//   twophase --scramble "R U R' U'" [--net]                               state after a scramble

#include <chrono>
#include <cstdlib>
#include <iostream>
#include <map>
#include <string>
#include <vector>

#include "twophase/twophase.hpp"

namespace {

void usage(const char* argv0) {
    std::cerr << "usage:\n"
              << "  " << argv0 << " [--tables DIR] <cubestring> [max_length=20] [timeout_s=3]\n"
              << "  " << argv0 << " [--tables DIR] --to <goalstring> <cubestring> [max_length] [timeout_s]\n"
              << "  " << argv0 << " [--tables DIR] --random N [--timeout T=1] [--max-length L=0]\n"
              << "  " << argv0 << " [--tables DIR] --generate\n"
              << "  " << argv0 << " --random-cube\n"
              << "  " << argv0 << " --scramble \"<moves>\" [--net]   (moves: R U' F2 or R1 U3 F2)\n"
              << "\nTables are read from / written to DIR (default: $TWOPHASE_TABLE_DIR or ./twophase).\n";
}

bool is_solved(const std::string& cube, const std::string& solution) {
    twophase::FaceCube fc;
    if (fc.from_string(cube)) return false;
    twophase::CubieCube cc = fc.to_cubie_cube();
    cc.apply_moves(twophase::parse_moves(solution));
    return cc == twophase::CubieCube{};
}

int performance_test(const twophase::Solver& solver, int n, double timeout, int max_length) {
    std::map<int, int> histogram;
    long total_moves = 0;
    int failures = 0;
    double total_time = 0, worst_time = 0;
    for (int i = 0; i < n; ++i) {
        const std::string cube = twophase::random_cube();
        const auto t0 = std::chrono::steady_clock::now();
        const std::string sol = solver.solve(cube, max_length, timeout);
        const double dt = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
        total_time += dt;
        worst_time = std::max(worst_time, dt);
        if (!is_solved(cube, sol)) {
            std::cerr << "FAILED: " << cube << " -> " << sol << "\n";
            ++failures;
            continue;
        }
        const int len = static_cast<int>(twophase::parse_moves(sol).size());
        ++histogram[len];
        total_moves += len;
        std::cout << (i + 1) << ": " << sol << "  [" << dt << " s]\n";
    }
    std::cout << "\nsolution length histogram:\n";
    for (const auto& [len, cnt] : histogram) std::cout << "  " << len << ": " << cnt << "\n";
    std::cout << "average " << static_cast<double>(total_moves) / std::max(1, n - failures) << " moves, "
              << total_time / std::max(1, n) << " s per cube (worst " << worst_time << " s)\n";
    if (failures) std::cout << failures << " FAILURES\n";
    return failures ? 1 : 0;
}

}  // namespace

int main(int argc, char** argv) {
    std::string table_dir = twophase::default_table_dir();
    std::string goal;
    int random_n = -1;
    bool generate_only = false;
    double timeout = -1;
    int max_length = -1;
    std::vector<std::string> positional;

    try {
        for (int i = 1; i < argc; ++i) {
            const std::string a = argv[i];
            auto next = [&]() -> std::string {
                if (i + 1 >= argc) throw std::invalid_argument("missing value for " + a);
                return argv[++i];
            };
            if (a == "-h" || a == "--help") {
                usage(argv[0]);
                return 0;
            } else if (a == "--tables") {
                table_dir = next();
            } else if (a == "--to") {
                goal = next();
            } else if (a == "--random") {
                random_n = std::stoi(next());
            } else if (a == "--timeout") {
                timeout = std::stod(next());
            } else if (a == "--max-length") {
                max_length = std::stoi(next());
            } else if (a == "--generate") {
                generate_only = true;
            } else if (a == "--scramble") {
                // Apply moves to a solved cube and print the resulting state (no tables needed).
                twophase::CubieCube cc;
                cc.apply_moves(twophase::parse_moves(next()));
                const twophase::FaceCube fc = cc.to_facelet_cube();
                const bool net = i + 1 < argc && std::string(argv[i + 1]) == "--net";
                std::cout << (net ? fc.to_2dstring() : fc.to_string() + "\n");
                return 0;
            } else if (a == "--random-cube") {
                std::cout << twophase::random_cube() << "\n";
                return 0;
            } else {
                positional.push_back(a);
            }
        }

        if (random_n < 0 && !generate_only) {
            if (positional.empty() || positional.size() > 3) {
                usage(argv[0]);
                return 2;
            }
            if (positional.size() >= 2) max_length = std::stoi(positional[1]);
            if (positional.size() >= 3) timeout = std::stod(positional[2]);
        }
    } catch (const std::exception& e) {
        std::cerr << "error: " << e.what() << "\n";
        usage(argv[0]);
        return 2;
    }

    const twophase::Solver solver(twophase::Tables::load_or_generate(table_dir, &std::cerr));
    if (generate_only) return 0;

    if (random_n >= 0)
        return performance_test(solver, random_n, timeout < 0 ? 1.0 : timeout, max_length < 0 ? 0 : max_length);

    if (max_length < 0) max_length = 20;
    if (timeout < 0) timeout = 3.0;
    const std::string result = goal.empty() ? solver.solve(positional[0], max_length, timeout)
                                            : solver.solveto(positional[0], goal, max_length, timeout);
    std::cout << result << "\n";
    return result.find("Error") == std::string::npos ? 0 : 1;
}
