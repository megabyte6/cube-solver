// Facelet-level cube representation.
#pragma once

#include <array>
#include <cstdint>
#include <optional>
#include <string>

#include "twophase/enums.hpp"

namespace twophase {

struct CubieCube;

// Facelet <-> cubie mapping tables.
// clang-format off
inline constexpr uint8_t cornerFacelet[8][3] = {
    {fl::U9, fl::R1, fl::F3}, {fl::U7, fl::F1, fl::L3}, {fl::U1, fl::L1, fl::B3}, {fl::U3, fl::B1, fl::R3},
    {fl::D3, fl::F9, fl::R7}, {fl::D1, fl::L9, fl::F7}, {fl::D7, fl::B9, fl::L7}, {fl::D9, fl::R9, fl::B7},
};
inline constexpr uint8_t edgeFacelet[12][2] = {
    {fl::U6, fl::R2}, {fl::U8, fl::F2}, {fl::U4, fl::L2}, {fl::U2, fl::B2}, {fl::D6, fl::R8}, {fl::D2, fl::F8},
    {fl::D4, fl::L8}, {fl::D8, fl::B8}, {fl::F6, fl::R4}, {fl::F4, fl::L6}, {fl::B6, fl::L4}, {fl::B4, fl::R6},
};
inline constexpr uint8_t cornerColor[8][3] = {
    {U, R, F}, {U, F, L}, {U, L, B}, {U, B, R}, {D, F, R}, {D, L, F}, {D, B, L}, {D, R, B},
};
inline constexpr uint8_t edgeColor[12][2] = {
    {U, R}, {U, F}, {U, L}, {U, B}, {D, R}, {D, F}, {D, L}, {D, B}, {F, R}, {F, L}, {B, L}, {B, R},
};
// clang-format on

// Layout of 54-letter cube strings: faces in order U F D B L R, each read row by row on this
// net (B hangs below D, so it is upside down), the same layout as the robot's bitmap format:
//
//          U
//       L  F  R
//          D
//          B
//
// The internal Color/Facelet numbering (U R F D L B, B seen from behind with U on top) is
// Kociemba's, which the lookup tables depend on, so from_string/to_string convert.
inline constexpr uint8_t kStringFaceOrder[6] = {U, F, D, B, L, R};

// Index into a cube string of internal facelet i (0..53).
constexpr int string_index(int i) {
    int block = 0;
    while (kStringFaceOrder[block] != i / 9) ++block;
    const int pos = i % 9;
    return 9 * block + (i / 9 == B ? 8 - pos : pos);  // B is rotated 180 degrees
}

struct FaceCube {
    std::array<uint8_t, 54> f;

    FaceCube();  // solved cube

    // Parse a 54-letter cube string (face order U F D B L R). Returns an error message, or std::nullopt if the string is OK.
    std::optional<std::string> from_string(const std::string& s);

    std::string to_string() const;
    std::string to_2dstring() const;

    // Unmatched positions keep -1; CubieCube::verify() reports them.
    CubieCube to_cubie_cube() const;
};

}  // namespace twophase
