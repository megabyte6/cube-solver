// Protocol parsing/dispatch tests with recorded (fake) motors.

#include <iostream>

#include "bitmap_state.hpp"
#include "protocol.hpp"
#include "test_framework.hpp"
#include "twophase/twophase.hpp"

namespace {

class FakeMotors : public hal::MotorController {
   public:
    void run(const std::vector<hal::FaceTurn>& turns) override {
        for (const auto& t : turns) {
            if (fail_on_face == t.face) throw hal::MotorFault("stalled");
            done.push_back(t);
            cube.apply_move(to_solver_move(t));
        }
    }
    void park() noexcept override { ++parked; }

    static int to_solver_move(const hal::FaceTurn& t) {
        const int face = static_cast<int>(std::string("URFDLB").find(t.face));
        return 3 * face + (t.quarters == 1 ? 0 : t.quarters == 2 ? 1 : 2);
    }

    std::vector<hal::FaceTurn> done;
    twophase::CubieCube cube;  // tracks what the motors did to a cube
    char fail_on_face = 0;
    int parked = 0;
};

const twophase::Solver& solver() {
    static const twophase::Solver s(twophase::Tables::load_or_generate(twophase::default_table_dir(), &std::cerr));
    return s;
}

std::string code_of(const std::string& reply) {
    if (reply.rfind("ERR ", 0) != 0) return "";
    const auto sp = reply.find(' ', 4);
    return reply.substr(4, sp == std::string::npos ? std::string::npos : sp - 4);
}

const std::string kSolved = "UUUUUUUUUFFFFFFFFFDDDDDDDDDBBBBBBBBBLLLLLLLLLRRRRRRRRR";

}  // namespace

TEST(move_notation) {
    using robot::parse_move;
    CHECK_EQ(parse_move("R").quarters, 1);
    CHECK_EQ(parse_move("U'").quarters, -1);
    CHECK_EQ(parse_move("F2").quarters, 2);
    CHECK_EQ(parse_move("B2").face, 'B');
    for (const char* bad : {"x", "y'", "z2", "r", "R3", "Rw", "M", "", "R''"}) {
        bool threw = false;
        try {
            parse_move(bad);
        } catch (const robot::ProtocolError& e) {
            threw = e.code == "BAD_MOVE";
        }
        if (!threw) ::tf::fail(__FILE__, __LINE__, std::string("accepted bad move '") + bad + "'");
    }
    for (int m = 0; m < twophase::N_MOVE; ++m)
        CHECK_EQ(robot::parse_move(robot::format_move(robot::solver_move_to_turn(m))).quarters,
                 robot::solver_move_to_turn(m).quarters);
    CHECK_EQ(robot::format_move(robot::solver_move_to_turn(twophase::R3)), std::string("R'"));
}

TEST(counterclockwise_is_one_reverse_turn) {
    // R' (solver R3) must be a single quarter turn in reverse, never three forward turns.
    FakeMotors motors;
    robot::CommandProcessor p(motors, solver());
    CHECK_EQ(p.handle("MOVE R'"), std::string("OK"));
    CHECK_EQ(motors.done.size(), size_t{1});
    CHECK_EQ(motors.done[0].quarters, -1);
    for (int m = 0; m < twophase::N_MOVE; ++m) {
        const int q = robot::solver_move_to_turn(m).quarters;
        CHECK_EQ(q, twophase::move_power(m) == 0 ? 1 : twophase::move_power(m) == 1 ? 2 : -1);
    }
    // A solution containing R' etc. is executed as exactly one turn per move.
    motors.done.clear();
    motors.cube = twophase::CubieCube{};
    motors.cube.apply_moves(twophase::parse_moves("R1 U1 F1 L1 B1 D1"));  // needs R' U' ... to undo
    const std::string reply = p.handle("SOLVE " + motors.cube.to_facelet_cube().to_string());
    std::cout << "  " << reply << "\n";
    CHECK_EQ(motors.done.size(), twophase::parse_moves(reply.substr(3)).size());
    CHECK(reply.find('3') == std::string::npos);
    CHECK(motors.cube == twophase::CubieCube{});
}

TEST(substitutions) {
    robot::Substitutions subs;
    robot::add_substitution(subs, "R'=R' R' R");
    robot::add_substitution(subs, " U2 = U U ");
    for (const char* bad : {"R'", "R'=", "=R", "R' U=R'", "R'=R", "R'=R' Q", "R'=R' R' R U"}) {
        bool threw = false;
        try {
            robot::add_substitution(subs, bad);
        } catch (const std::invalid_argument&) {
            threw = true;
        }
        if (!threw) ::tf::fail(__FILE__, __LINE__, std::string("accepted bad substitution '") + bad + "'");
    }

    // The motors run the replacements; the reply and the cube's final state are unchanged.
    FakeMotors motors;
    robot::CommandProcessor p(motors, solver(), {}, subs);
    CHECK_EQ(p.handle("MOVE F R' U2 R"), std::string("OK"));
    std::string ran;
    for (const auto& t : motors.done) ran += robot::format_move(t) + " ";
    CHECK_EQ(ran, std::string("F R' R' R U U R "));
    twophase::CubieCube expected;
    for (const char* m : {"F", "R'", "U2", "R"})
        expected.apply_move(FakeMotors::to_solver_move(robot::parse_move(m)));
    CHECK(motors.cube == expected);

    // SOLVE replies with the solver's moves and still solves the cube.
    twophase::CubieCube scrambled;
    scrambled.apply_moves(twophase::parse_moves("R3 U2 F1 R3 D1 L3 B2 R3"));
    motors.cube = scrambled;
    const std::string reply = p.handle("SOLVE " + scrambled.to_facelet_cube().to_string());
    CHECK_EQ(reply.substr(0, 3), std::string("OK "));
    CHECK(motors.cube == twophase::CubieCube{});
}

TEST(basic_commands) {
    FakeMotors motors;
    robot::CommandProcessor p(motors, solver());
    CHECK_EQ(p.handle("PING"), std::string("OK"));
    CHECK_EQ(p.handle("PING\r"), std::string("OK"));
    CHECK_EQ(code_of(p.handle("PING now")), std::string("BAD_ARGS"));
    CHECK_EQ(code_of(p.handle("")), std::string("BAD_COMMAND"));
    CHECK_EQ(code_of(p.handle("ping")), std::string("BAD_COMMAND"));  // case-sensitive
    CHECK_EQ(code_of(p.handle("FLY")), std::string("BAD_COMMAND"));
    CHECK_EQ(code_of(p.handle("MOVE " + std::string(300, 'R'))), std::string("BAD_ARGS"));
    CHECK(!p.quit_requested());
    CHECK_EQ(code_of(p.handle("QUIT now")), std::string("BAD_ARGS"));
    CHECK_EQ(p.handle("QUIT"), std::string("OK"));
    CHECK(p.quit_requested());
    CHECK_EQ(motors.parked, 1);
}

TEST(move_command) {
    FakeMotors motors;
    robot::CommandProcessor p(motors, solver());
    CHECK_EQ(p.handle("MOVE R U' F2"), std::string("OK"));
    CHECK_EQ(motors.done.size(), size_t{3});
    CHECK_EQ(code_of(p.handle("MOVE")), std::string("BAD_ARGS"));
    // All moves are validated before any runs.
    CHECK_EQ(code_of(p.handle("MOVE R y")), std::string("BAD_MOVE"));
    CHECK_EQ(code_of(p.handle("MOVE R Q")), std::string("BAD_MOVE"));
    CHECK_EQ(motors.done.size(), size_t{3});

    motors.fail_on_face = 'L';
    const std::string r = p.handle("MOVE R L");
    CHECK_EQ(code_of(r), std::string("MOTOR_FAULT"));
    std::cout << "  " << r << "\n";
}

TEST(solve_command) {
    FakeMotors motors;
    robot::CommandProcessor p(motors, solver());
    CHECK_EQ(p.handle("SOLVE " + kSolved), std::string("OK"));
    CHECK(motors.done.empty());

    // Scramble the motors' cube, then send its state: the solution must bring it back.
    p.handle("MOVE R U R' U' F2 D L2 B' D2 L");
    const std::string state = motors.cube.to_facelet_cube().to_string();
    const std::string reply = p.handle("SOLVE " + state);
    std::cout << "  " << reply << "\n";
    CHECK(reply.rfind("OK ", 0) == 0);
    CHECK(motors.cube == twophase::CubieCube{});

    // Random states.
    std::mt19937_64 rng(5);
    for (int i = 0; i < 20; ++i) {
        twophase::CubieCube c;
        c.randomize(rng);
        motors.cube = c;
        const std::string r = p.handle("SOLVE " + c.to_facelet_cube().to_string());
        CHECK(r.rfind("OK", 0) == 0);
        CHECK(motors.cube == twophase::CubieCube{});
    }
}

TEST(solve_errors) {
    FakeMotors motors;
    robot::CommandProcessor p(motors, solver());
    CHECK_EQ(code_of(p.handle("SOLVE")), std::string("BAD_ARGS"));
    CHECK_EQ(code_of(p.handle("SOLVE " + kSolved + " " + kSolved)), std::string("BAD_ARGS"));
    CHECK_EQ(code_of(p.handle("SOLVE UUU")), std::string("BAD_STATE"));
    std::string s = kSolved;
    s[0] = 'X';
    CHECK_EQ(code_of(p.handle("SOLVE " + s)), std::string("BAD_STATE"));
    s = kSolved;
    s[0] = 'R';
    CHECK_EQ(code_of(p.handle("SOLVE " + s)), std::string("BAD_STATE"));

    // Swap two stickers of one edge: right counts, impossible position.
    s = kSolved;
    std::swap(s[7], s[19]);  // U8 <-> F2
    const std::string r = p.handle("SOLVE " + s);
    std::cout << "  " << r << "\n";
    CHECK_EQ(code_of(r), std::string("UNSOLVABLE"));
    // Swapped centers.
    s = kSolved;
    std::swap(s[4], s[13]);
    CHECK_EQ(code_of(p.handle("SOLVE " + s)), std::string("UNSOLVABLE"));
    CHECK(motors.done.empty());
}

std::string state_after(const std::string& moves) {
    twophase::CubieCube c;
    c.apply_moves(twophase::parse_moves(moves));
    return c.to_facelet_cube().to_string();
}

// Expected bitmaps worked out by hand from the net in bitmap_state.hpp, not
// with the conversion code. Bytes per color (U F D B L R), faces U F D B L R.
TEST(bitmap_hand_worked_examples) {
    // Solved: color k fills face k.
    CHECK_EQ(robot::bitmap_hex_to_facelets("ff0000000000"
                                           "00ff00000000"
                                           "0000ff000000"
                                           "000000ff0000"
                                           "00000000ff00"
                                           "0000000000ff"),
             kSolved);
    // After U: top rows cycle F->L->B->R->F. B is upside down in the net, so
    // the row next to U is its bottom row (squares 7-9 = 0x07).
    const std::string after_u = "ff0000000000"   // U
                                "001f0000e000"   // F: rest of F, top of L
                                "0000ff000000"   // D
                                "000000f800e0"   // B: rest of B, top of R
                                "000000071f00"   // L: bottom of B, rest of L
                                "00e00000001f";  // R: top of F, rest of R
    CHECK_EQ(robot::bitmap_hex_to_facelets(after_u), state_after("U"));
    // After R: right columns cycle F->U->B->D->F. On B (upside down) the
    // column next to R is the bitmap's right column (squares 3,6,9 = 0x29).
    const std::string after_r = "d60000290000"   // U: rest of U, right of B
                                "29d600000000"   // F: right of U, rest of F
                                "0029d6000000"   // D: right of F, rest of D
                                "000029d60000"   // B: right of D, rest of B
                                "00000000ff00"   // L
                                "0000000000ff";  // R
    CHECK_EQ(robot::bitmap_hex_to_facelets(after_r), state_after("R"));
    // Upper-case hex is fine too.
    CHECK_EQ(robot::bitmap_hex_to_facelets("FF0000000000"
                                           "00FF00000000"
                                           "0000FF000000"
                                           "000000FF0000"
                                           "00000000FF00"
                                           "0000000000FF"),
             kSolved);
}

TEST(bitmap_round_trip) {
    std::mt19937_64 rng(11);
    for (int i = 0; i < 200; ++i) {
        twophase::CubieCube c;
        c.randomize(rng);
        const std::string state = c.to_facelet_cube().to_string();
        const std::string hex = robot::bitmaps_to_hex(robot::facelets_to_bitmaps(state));
        CHECK_EQ(hex.size(), robot::kBitmapHexDigits);
        CHECK_EQ(robot::bitmap_hex_to_facelets(hex), state);
    }
}

TEST(solve_with_bitmaps) {
    FakeMotors motors;
    robot::CommandProcessor p(motors, solver());
    std::mt19937_64 rng(6);
    for (int i = 0; i < 20; ++i) {
        twophase::CubieCube c;
        c.randomize(rng);
        motors.cube = c;
        const std::string state = c.to_facelet_cube().to_string();
        const std::string r = p.handle("SOLVE " + robot::bitmaps_to_hex(robot::facelets_to_bitmaps(state)));
        CHECK(r.rfind("OK", 0) == 0);
        CHECK(motors.cube == twophase::CubieCube{});
    }
}

TEST(bitmap_errors) {
    FakeMotors motors;
    robot::CommandProcessor p(motors, solver());
    const robot::Bitmaps solved = robot::facelets_to_bitmaps(kSolved);
    const auto reply = [&](const robot::Bitmaps& bm) { return p.handle("SOLVE " + robot::bitmaps_to_hex(bm)); };

    robot::Bitmaps bm = solved;
    bm[0] &= 0x7f;  // U square 1 has no color
    std::string r = reply(bm);
    std::cout << "  " << r << "\n";
    CHECK_EQ(code_of(r), std::string("BAD_STATE"));

    bm = solved;
    bm[6 * 1 + 0] |= 0x80;  // U square 1 also claimed by color 2
    r = reply(bm);
    std::cout << "  " << r << "\n";
    CHECK_EQ(code_of(r), std::string("BAD_STATE"));

    bm = solved;  // move U square 1 from color 1 to color 2: 10 of color 2
    bm[0] &= 0x7f;
    bm[6 * 1 + 0] |= 0x80;
    CHECK_EQ(code_of(reply(bm)), std::string("BAD_STATE"));

    std::string hex = robot::bitmaps_to_hex(solved);
    hex[5] = 'g';
    CHECK_EQ(code_of(p.handle("SOLVE " + hex)), std::string("BAD_STATE"));

    // Swap the two stickers of the U-F edge: valid bitmaps, impossible cube.
    std::string s = kSolved;
    std::swap(s[7], s[19]);
    r = reply(robot::facelets_to_bitmaps(s));
    std::cout << "  " << r << "\n";
    CHECK_EQ(code_of(r), std::string("UNSOLVABLE"));
    CHECK(motors.done.empty());
}

TEST_MAIN()
