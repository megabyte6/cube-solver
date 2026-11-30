// Enumerations, conventions and constants of the two-phase solver.
#pragma once

#include <array>
#include <cstdint>
#include <string>

namespace twophase {

// Colors / faces. The values also identify faces.
enum Color : uint8_t { U = 0, R, F, D, L, B };

// Facelets. Index = 9*face + (pos-1). Scoped in `fl` because the names
// collide with the move names.
namespace fl {
// clang-format off
enum Facelet : uint8_t {
    U1 = 0, U2, U3, U4, U5, U6, U7, U8, U9,
    R1, R2, R3, R4, R5, R6, R7, R8, R9,
    F1, F2, F3, F4, F5, F6, F7, F8, F9,
    D1, D2, D3, D4, D5, D6, D7, D8, D9,
    L1, L2, L3, L4, L5, L6, L7, L8, L9,
    B1, B2, B3, B4, B5, B6, B7, B8, B9,
};
// clang-format on
}  // namespace fl

// Corners and edges.
enum Corner : uint8_t { URF = 0, UFL, ULB, UBR, DFR, DLF, DBL, DRB };
enum Edge : uint8_t { UR = 0, UF, UL, UB, DR, DF, DL, DB, FR, FL, BL, BR };

// Moves. m = 3*face + k; k=0: 90° cw, k=1: 180°, k=2: 270°.
// clang-format off
enum Move : uint8_t {
    U1 = 0, U2, U3, R1, R2, R3, F1, F2, F3,
    D1, D2, D3, L1, L2, L3, B1, B2, B3,
};
// clang-format on

// Constants.
inline constexpr int N_PERM_4 = 24;
inline constexpr int N_CHOOSE_8_4 = 70;
inline constexpr int N_MOVE = 18;
inline constexpr int N_TWIST = 2187;
inline constexpr int N_FLIP = 2048;
inline constexpr int N_SLICE_SORTED = 11880;
inline constexpr int N_SLICE = 495;
inline constexpr int N_FLIPSLICE_CLASS = 64430;
inline constexpr int N_U_EDGES_PHASE2 = 1680;
inline constexpr int N_CORNERS = 40320;
inline constexpr int N_CORNERS_CLASS = 2768;
inline constexpr int N_UD_EDGES = 40320;
inline constexpr int N_SYM = 48;
inline constexpr int N_SYM_D4h = 16;

// Phase-2 moves in search order: U1 U2 U3 R2 F2 D1 D2 D3 L2 B2.
inline constexpr std::array<uint8_t, 10> kPhase2Moves = {U1, U2, U3, R2, F2, D1, D2, D3, L2, B2};

constexpr int move_face(int m) { return m / 3; }
constexpr int move_power(int m) { return m % 3; }
constexpr int inverse_move(int m) { return 3 * (m / 3) + (2 - m % 3); }

constexpr bool is_phase2_move(int m) {
    constexpr uint32_t mask = (1u << U1) | (1u << U2) | (1u << U3) | (1u << R2) | (1u << F2) |
                              (1u << D1) | (1u << D2) | (1u << D3) | (1u << L2) | (1u << B2);
    return (mask >> m) & 1u;
}

// Two-character move name, e.g. "R2".
inline std::string move_name(int m) {
    return {"URFDLB"[move_face(m)], static_cast<char>('1' + move_power(m))};
}

}  // namespace twophase
