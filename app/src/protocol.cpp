#include "protocol.hpp"

#include <array>
#include <exception>
#include <stdexcept>

#include "bitmap_state.hpp"
#include "twophase/cubiecube.hpp"
#include "twophase/enums.hpp"
#include "twophase/facecube.hpp"

namespace robot {

namespace {

std::vector<std::string> split(const std::string& line) {
    std::vector<std::string> tokens;
    size_t i = 0;
    while (i < line.size()) {
        while (i < line.size() && line[i] == ' ') ++i;
        const size_t j = line.find(' ', i);
        const size_t end = j == std::string::npos ? line.size() : j;
        if (end > i) tokens.push_back(line.substr(i, end - i));
        i = end;
    }
    return tokens;
}

// Make a message safe to put on one protocol line: printable ASCII only, bounded length.
std::string sanitize(const std::string& s) {
    std::string out;
    for (char c : s) {
        if (out.size() >= 200) {
            out += "...";
            break;
        }
        out += (c >= 0x20 && c < 0x7f) ? c : '?';
    }
    return out;
}

std::string error_reply(const ProtocolError& e) {
    std::string r = "ERR " + e.code;
    if (!e.message.empty()) r += " " + sanitize(e.message);
    return r;
}

void expect_no_args(const std::vector<std::string>& args, const char* cmd) {
    if (!args.empty()) throw ProtocolError{"BAD_ARGS", std::string(cmd) + " takes no arguments"};
}

}  // namespace

hal::FaceTurn parse_move(const std::string& token) {
    const auto bad = [&](const std::string& why) { return ProtocolError{"BAD_MOVE", why}; };
    if (token.empty() || token.size() > 2) throw bad("unknown move '" + token + "'");

    int quarters = 1;
    if (token.size() == 2) {
        if (token[1] == '\'')
            quarters = -1;
        else if (token[1] == '2')
            quarters = 2;
        else
            throw bad("unknown move '" + token + "'");
    }

    const char f = token[0];
    if (f == 'x' || f == 'y' || f == 'z')
        throw bad("whole-cube rotation '" + token + "' is not supported by this robot (face turns only)");
    if (std::string("UDLRFB").find(f) == std::string::npos) throw bad("unknown move '" + token + "'");
    return {f, quarters};
}

std::string format_move(const hal::FaceTurn& t) {
    std::string s(1, t.face);
    if (t.quarters == 2) s += '2';
    if (t.quarters == -1) s += '\'';
    return s;
}

hal::FaceTurn solver_move_to_turn(int m) {
    static constexpr std::array<int, 3> kQuarters = {1, 2, -1};  // solver powers 1, 2, 3
    return {"URFDLB"[twophase::move_face(m)], kQuarters[twophase::move_power(m)]};
}

namespace {

int turn_to_solver_move(const hal::FaceTurn& t) {
    const int face = static_cast<int>(std::string("URFDLB").find(t.face));
    return 3 * face + (t.quarters == 1 ? 0 : t.quarters == 2 ? 1 : 2);
}

std::vector<hal::FaceTurn> parse_moves_or_throw(const std::string& text) {
    std::vector<hal::FaceTurn> turns;
    for (const auto& tok : split(text)) {
        try {
            turns.push_back(parse_move(tok));
        } catch (const ProtocolError& e) {
            throw std::invalid_argument(e.message);
        }
    }
    return turns;
}

}  // namespace

void add_substitution(Substitutions& subs, const std::string& spec) {
    const auto eq = spec.find('=');
    if (eq == std::string::npos) throw std::invalid_argument("substitution '" + spec + "' needs the form MOVE=MOVES");
    const auto from = parse_moves_or_throw(spec.substr(0, eq));
    const auto to = parse_moves_or_throw(spec.substr(eq + 1));
    if (from.size() != 1)
        throw std::invalid_argument("substitution '" + spec + "' must have exactly one move before '='");
    if (to.empty()) throw std::invalid_argument("substitution '" + spec + "' has no moves after '='");

    // The rest of the system assumes the requested move happened, so the replacement must
    // have exactly the same effect on the cube.
    twophase::CubieCube want, got;
    want.apply_move(turn_to_solver_move(from[0]));
    for (const auto& t : to) got.apply_move(turn_to_solver_move(t));
    if (!(want == got))
        throw std::invalid_argument("substitution '" + spec + "': the moves after '=' don't have the same effect as " +
                                    format_move(from[0]));
    subs[format_move(from[0])] = to;
}

std::vector<hal::FaceTurn> apply_substitutions(const Substitutions& subs, const std::vector<hal::FaceTurn>& turns) {
    if (subs.empty()) return turns;
    std::vector<hal::FaceTurn> out;
    for (const auto& t : turns) {
        const auto it = subs.find(format_move(t));
        if (it == subs.end())
            out.push_back(t);
        else
            out.insert(out.end(), it->second.begin(), it->second.end());
    }
    return out;
}

CommandProcessor::CommandProcessor(hal::MotorController& motors, const twophase::Solver& solver, SolveOptions opts,
                                   Substitutions subs)
    : motors_(motors), solver_(solver), opts_(opts), subs_(std::move(subs)) {}

std::string CommandProcessor::handle(const std::string& raw) {
    std::string line = raw;
    if (!line.empty() && line.back() == '\r') line.pop_back();  // tolerate CRLF

    try {
        if (line.size() > kMaxLineLength)
            throw ProtocolError{"BAD_ARGS", "line longer than " + std::to_string(kMaxLineLength) + " characters"};
        std::vector<std::string> tokens = split(line);
        if (tokens.empty()) throw ProtocolError{"BAD_COMMAND", "empty command"};

        const std::string cmd = tokens.front();
        tokens.erase(tokens.begin());

        if (cmd == "PING") {
            expect_no_args(tokens, "PING");
            return "OK";
        }
        if (cmd == "MOVE") return cmd_move(tokens);
        if (cmd == "SOLVE") return cmd_solve(tokens);
        if (cmd == "QUIT") {
            expect_no_args(tokens, "QUIT");
            motors_.park();
            quit_ = true;
            return "OK";
        }
        throw ProtocolError{"BAD_COMMAND", "unknown command '" + cmd + "'"};
    } catch (const ProtocolError& e) {
        return error_reply(e);
    } catch (const hal::MotionAborted&) {
        throw;
    } catch (const hal::MotorFault& e) {
        return error_reply({"MOTOR_FAULT", e.what()});
    } catch (const std::exception& e) {
        // Should not happen; report rather than crash. The cube may have moved.
        return error_reply({"MOTOR_FAULT", std::string("internal error: ") + e.what()});
    }
}

void CommandProcessor::run_turns(const std::vector<hal::FaceTurn>& turns) {
    if (!turns.empty()) motors_.run(apply_substitutions(subs_, turns));
}

std::string CommandProcessor::cmd_move(const std::vector<std::string>& args) {
    if (args.empty()) throw ProtocolError{"BAD_ARGS", "MOVE needs at least one move"};
    std::vector<hal::FaceTurn> turns;
    turns.reserve(args.size());
    for (const auto& a : args) turns.push_back(parse_move(a));  // validate all before moving
    run_turns(turns);
    return "OK";
}

std::string CommandProcessor::cmd_solve(const std::vector<std::string>& args) {
    if (args.size() != 1) throw ProtocolError{"BAD_ARGS", "SOLVE needs exactly one cube state"};

    // The state is either color bitmaps (72 hex digits, what the Python side
    // sends) or a 54-letter facelet string (handy for typing by hand).
    const std::string state = args[0].size() == kBitmapHexDigits ? bitmap_hex_to_facelets(args[0]) : args[0];

    // BAD_STATE: format checks.
    if (state.size() != 54)
        throw ProtocolError{"BAD_STATE", "state has " + std::to_string(state.size()) +
                                             " characters, expected 54 letters or " +
                                             std::to_string(kBitmapHexDigits) + " hex digits"};
    int count[6] = {};
    for (char c : state) {
        const auto k = std::string("URFDLB").find(c);
        if (k == std::string::npos) throw ProtocolError{"BAD_STATE", std::string("invalid letter '") + c + "'"};
        ++count[k];
    }
    for (int k = 0; k < 6; ++k)
        if (count[k] != 9)
            throw ProtocolError{"BAD_STATE", std::string("expected 9 of each letter, got ") + std::to_string(count[k]) +
                                                 " of " + "URFDLB"[k]};

    // UNSOLVABLE: well-formed but not a reachable position.
    for (int k = 0; k < 6; ++k)
        if (state[9 * k + 4] != "UFDBLR"[k])
            throw ProtocolError{"UNSOLVABLE", std::string("center of face ") + "UFDBLR"[k] + " is " + state[9 * k + 4]};
    twophase::FaceCube fc;
    fc.from_string(state);
    if (auto err = fc.to_cubie_cube().verify()) {
        std::string msg = *err;
        if (msg.rfind("Error: ", 0) == 0) msg = msg.substr(7);
        throw ProtocolError{"UNSOLVABLE", msg};
    }

    const std::string solution = solver_.solve(state, opts_.max_length, opts_.timeout_s);
    if (solution.rfind("Error", 0) == 0) throw ProtocolError{"UNSOLVABLE", solution};

    std::vector<hal::FaceTurn> turns;
    for (int m : twophase::parse_moves(solution)) turns.push_back(solver_move_to_turn(m));
    run_turns(turns);

    std::string reply = "OK";
    for (const auto& t : turns) reply += " " + format_move(t);
    return reply;
}

}  // namespace robot
