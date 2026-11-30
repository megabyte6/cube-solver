// Cubie-level cube representation and coordinates.
#pragma once

#include <array>
#include <cstdint>
#include <optional>
#include <random>
#include <string>
#include <vector>

namespace twophase {

struct FaceCube;

struct CubieCube {
    std::array<int8_t, 8> cp{0, 1, 2, 3, 4, 5, 6, 7};  // cp[i] = corner cubie at position i
    std::array<int8_t, 8> co{};                        // 0..2 regular, 3..5 mirrored (symmetry cubes only)
    std::array<int8_t, 12> ep{0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11};  // ep[i] = edge cubie at position i
    std::array<int8_t, 12> eo{};                                      // 0..1

    CubieCube() = default;
    CubieCube(const std::array<int8_t, 8>& cp_, const std::array<int8_t, 8>& co_,
              const std::array<int8_t, 12>& ep_, const std::array<int8_t, 12>& eo_)
        : cp(cp_), co(co_), ep(ep_), eo(eo_) {}

    bool operator==(const CubieCube&) const = default;

    // a := a*b (apply a, then b).
    void corner_multiply(const CubieCube& b);
    void edge_multiply(const CubieCube& b);
    void multiply(const CubieCube& b) {
        corner_multiply(b);
        edge_multiply(b);
    }
    void apply_move(int m);
    void apply_moves(const std::vector<int>& moves) {
        for (int m : moves) apply_move(m);
    }

    CubieCube inverse() const;

    int corner_parity() const;
    int edge_parity() const;

    // Indices j of symmetries S_j with S_j*c*S_j^-1 == c, plus j+48 for antisymmetries.
    std::vector<int> symmetries() const;

    // Returns an error message, or std::nullopt if the cube is valid.
    std::optional<std::string> verify() const;

    FaceCube to_facelet_cube() const;

    // Uniformly random solvable cube.
    void randomize(std::mt19937_64& rng);

    // Coordinates.
    int get_twist() const;
    void set_twist(int twist);
    int get_flip() const;
    void set_flip(int flip);
    int get_slice() const;
    void set_slice(int idx);
    int get_slice_sorted() const;
    void set_slice_sorted(int idx);
    int get_u_edges() const;
    void set_u_edges(int idx);
    int get_d_edges() const;
    void set_d_edges(int idx);
    int get_corners() const;
    void set_corners(int idx);
    // Only defined if ep[0..7] is a permutation of 0..7 (cube in H); returns -1 otherwise.
    int get_ud_edges() const;
    void set_ud_edges(int idx);
    void set_edges(int64_t idx);  // full edge permutation, idx < 12!
};

// The six basic face turns, indexed by face (U,R,F,D,L,B).
const CubieCube& basic_move_cube(int face);
// moveCube[3*face+k] = basicMoveCube[face]^(k+1).
const CubieCube& move_cube(int m);

// Binomial coefficient C(n,k) for 0 <= n,k <= 12.
int c_nk(int n, int k);

}  // namespace twophase
