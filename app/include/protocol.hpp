// Command protocol between the Python controller and this executor (described in README.md).
// Pure parsing and dispatch: no I/O.
#pragma once

#include <map>
#include <optional>
#include <string>
#include <vector>

#include "hal/motors.hpp"
#include "twophase/solver.hpp"

namespace robot {

inline constexpr size_t kMaxLineLength = 256;

struct SolveOptions {
    int max_length = 20;
    double timeout_s = 3.0;
};

// Error raised while handling a command; becomes "ERR <code> <message>".
struct ProtocolError {
    std::string code;
    std::string message;
};

// Parse one Singmaster move ("R", "U'", "F2"). Throws ProtocolError{BAD_MOVE} for unknown moves
// and for whole-cube rotations (x, y, z), which this robot cannot perform.
hal::FaceTurn parse_move(const std::string& token);

// Format a face turn in Singmaster notation.
std::string format_move(const hal::FaceTurn& turn);

// Convert a solver move index (twophase::Move) to a face turn.
hal::FaceTurn solver_move_to_turn(int m);

// Turns the motors run in place of a given turn, keyed by that turn in Singmaster notation
// (e.g. "R'" -> R' R' R). A workaround for a motor that struggles with one move. Applies to
// MOVE and SOLVE alike; replies still list the moves as requested. Replacements are not
// themselves substituted again, so a turn may appear in its own replacement.
using Substitutions = std::map<std::string, std::vector<hal::FaceTurn>>;

// Parse a substitution such as "R'=R' R' R" and add it to `subs` (replacing any earlier one
// for the same turn). Throws std::invalid_argument if the text is malformed, a move is
// unknown, or the replacement doesn't leave the cube in the same state as the original turn.
void add_substitution(Substitutions& subs, const std::string& spec);

// The turns the motors actually run for `turns`, after substitutions.
std::vector<hal::FaceTurn> apply_substitutions(const Substitutions& subs, const std::vector<hal::FaceTurn>& turns);

class CommandProcessor {
   public:
    CommandProcessor(hal::MotorController& motors, const twophase::Solver& solver, SolveOptions opts = {},
                     Substitutions subs = {});

    // Handle one command line (without the trailing newline) and return exactly one reply line
    // (without newline). Never throws for bad input. hal::MotionAborted propagates to the caller.
    std::string handle(const std::string& line);

    // True once QUIT has been handled; the caller should exit after sending the reply.
    bool quit_requested() const { return quit_; }

   private:
    std::string cmd_move(const std::vector<std::string>& args);
    std::string cmd_solve(const std::vector<std::string>& args);
    void run_turns(const std::vector<hal::FaceTurn>& turns);

    hal::MotorController& motors_;
    const twophase::Solver& solver_;
    SolveOptions opts_;
    Substitutions subs_;
    bool quit_ = false;
};

}  // namespace robot
