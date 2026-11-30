#include "twophase/symmetry.hpp"

#include <stdexcept>

namespace twophase {

namespace {

// Basic symmetries
// clang-format off
const CubieCube kRotUrf3{
    {URF, DFR, DLF, UFL, UBR, DRB, DBL, ULB}, {1, 2, 1, 2, 2, 1, 2, 1},
    {UF, FR, DF, FL, UB, BR, DB, BL, UR, DR, DL, UL}, {1, 0, 1, 0, 1, 0, 1, 0, 1, 1, 1, 1}};
const CubieCube kRotF2{
    {DLF, DFR, DRB, DBL, UFL, URF, UBR, ULB}, {0, 0, 0, 0, 0, 0, 0, 0},
    {DL, DF, DR, DB, UL, UF, UR, UB, FL, FR, BR, BL}, {0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0}};
const CubieCube kRotU4{
    {UBR, URF, UFL, ULB, DRB, DFR, DLF, DBL}, {0, 0, 0, 0, 0, 0, 0, 0},
    {UB, UR, UF, UL, DB, DR, DF, DL, BR, FR, FL, BL}, {0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 1, 1}};
const CubieCube kMirrLr2{
    {UFL, URF, UBR, ULB, DLF, DFR, DRB, DBL}, {3, 3, 3, 3, 3, 3, 3, 3},
    {UL, UF, UR, UB, DL, DF, DR, DB, FL, FR, BR, BL}, {0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0}};
// clang-format on

SymmetryData build() {
    SymmetryData d;

    // All 48 symmetries as products of the basic ones.
    CubieCube cc;
    int idx = 0;
    for (int urf3 = 0; urf3 < 3; ++urf3) {
        for (int f2 = 0; f2 < 2; ++f2) {
            for (int u4 = 0; u4 < 4; ++u4) {
                for (int lr2 = 0; lr2 < 2; ++lr2) {
                    d.sym_cube[idx++] = cc;
                    cc.multiply(kMirrLr2);
                }
                cc.multiply(kRotU4);
            }
            cc.multiply(kRotF2);
        }
        cc.multiply(kRotUrf3);
    }

    // Inverse of each symmetry.
    const CubieCube id;
    for (int j = 0; j < N_SYM; ++j) {
        bool found = false;
        for (int i = 0; i < N_SYM && !found; ++i) {
            CubieCube c = d.sym_cube[j];
            c.multiply(d.sym_cube[i]);
            if (c == id) {
                d.inv_idx[j] = static_cast<uint8_t>(i);
                found = true;
            }
        }
        if (!found) throw std::logic_error("symmetry without inverse");
    }

    for (int s = 0; s < N_SYM; ++s) {
        for (int m = 0; m < N_MOVE; ++m) {
            CubieCube ss = d.sym_cube[s];
            ss.multiply(move_cube(m));
            ss.multiply(d.sym_cube[d.inv_idx[s]]);
            bool found = false;
            for (int m2 = 0; m2 < N_MOVE && !found; ++m2) {
                if (ss == move_cube(m2)) {
                    d.conj_move[N_MOVE * s + m] = static_cast<uint8_t>(m2);
                    found = true;
                }
            }
            if (!found) throw std::logic_error("conjugated move is not a move");
        }
    }
    return d;
}

}  // namespace

const SymmetryData& symmetry() {
    static const SymmetryData data = build();
    return data;
}

}  // namespace twophase
