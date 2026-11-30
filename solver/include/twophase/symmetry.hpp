// The 48 cube symmetries and derived tables.
#pragma once

#include <array>
#include <cstdint>

#include "twophase/cubiecube.hpp"
#include "twophase/enums.hpp"

namespace twophase {

struct SymmetryData {
    // symCube[16*urf3 + 8*f2 + 2*u4 + lr2] = URF3^urf3 * F2^f2 * U4^u4 * LR2^lr2
    std::array<CubieCube, N_SYM> sym_cube;
    // inv_idx[j] = i with S_j * S_i = identity
    std::array<uint8_t, N_SYM> inv_idx;
    // conj_move[18*s + m] = m2 with S_s * M_m * S_s^-1 == M_m2
    std::array<uint8_t, N_SYM * N_MOVE> conj_move;
};

// Computed once on first use (thread-safe), immutable afterwards.
const SymmetryData& symmetry();

}  // namespace twophase
