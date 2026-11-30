// Command protocol between the Python controller and this executor (described in README.md).
// Pure parsing and dispatch: no I/O.
#pragma once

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

class CommandProcessor {
   public:
    CommandProcessor(hal::MotorController& motors, const twophase::Solver& solver, SolveOptions opts = {});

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
    bool quit_ = false;
};

}  // namespace robot
