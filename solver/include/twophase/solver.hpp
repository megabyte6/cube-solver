// Two-phase search and public API.
#pragma once

#include <memory>
#include <string>
#include <vector>

#include "twophase/tables.hpp"

namespace twophase {

class Solver {
   public:
    explicit Solver(std::shared_ptr<const Tables> tables);

    // Solve a 54-character facelet string. Returns e.g. "R2 U1 F3 (3f)", or an error message
    // starting with "Error:". Stops at the first solution with <= max_length moves, or once
    // timeout_s has elapsed and some solution exists. max_length = 0 searches for the full timeout.
    std::string solve(const std::string& cube, int max_length = 20, double timeout_s = 3.0) const;

    // Find a maneuver that transforms `cube` into `goal`.
    std::string solveto(const std::string& cube, const std::string& goal, int max_length = 20,
                        double timeout_s = 3.0) const;

    const Tables& tables() const { return *tables_; }

   private:
    std::shared_ptr<const Tables> tables_;
};

// Table directory used by init()/solve() when none is given: $TWOPHASE_TABLE_DIR, else "twophase".
std::string default_table_dir();

// Load (or generate and save) the tables used by the free functions below. Calling it again with
// a different directory reloads. If never called, the first solve() calls init(default_table_dir()).
void init(const std::string& table_dir = default_table_dir());

std::string solve(const std::string& cube, int max_length = 20, double timeout_s = 3.0);
std::string solveto(const std::string& cube, const std::string& goal, int max_length = 20,
                    double timeout_s = 3.0);

// Facelet string of a uniformly random cube.
std::string random_cube();

// Parse a solution string such as "R2 U1 F3 (3f)" into move indices. The "(Nf)" suffix is
// optional. Also accepts "R", "R'" and "R2" style. Throws std::invalid_argument on bad input.
std::vector<int> parse_moves(const std::string& solution);

}  // namespace twophase
