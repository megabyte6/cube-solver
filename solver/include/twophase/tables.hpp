// Move, symmetry-conjugation, class and pruning tables.
#pragma once

#include <cstdint>
#include <filesystem>
#include <iosfwd>
#include <memory>
#include <vector>

#include "twophase/enums.hpp"

namespace twophase {

inline constexpr uint64_t N_PHASE1_PRUN_ENTRIES = uint64_t{N_FLIPSLICE_CLASS} * N_TWIST;  // 140,908,410
inline constexpr uint64_t N_PHASE2_PRUN_ENTRIES = uint64_t{N_CORNERS_CLASS} * N_UD_EDGES;  // 111,605,760
inline constexpr uint64_t N_PHASE1_PRUN_WORDS = N_PHASE1_PRUN_ENTRIES / 16 + 1;           // 8,806,776
inline constexpr uint64_t N_PHASE2_PRUN_WORDS = N_PHASE2_PRUN_ENTRIES / 16;               // 6,975,360

// 2-bit packed pruning-table access.
inline uint32_t prun_get(const uint32_t* t, uint64_t ix) { return (t[ix >> 4] >> ((ix & 15) * 2)) & 3; }
inline void prun_set(uint32_t* t, uint64_t ix, uint32_t v) {
    const unsigned sh = static_cast<unsigned>(ix & 15) * 2;
    t[ix >> 4] = (t[ix >> 4] & ~(3u << sh)) | (v << sh);
}

// All precomputed data. Immutable once built; share one instance read-only between threads.
struct Tables {
    // Move tables, index 18*coord + m.
    std::vector<uint16_t> twist_move;
    std::vector<uint16_t> flip_move;
    std::vector<uint16_t> slice_sorted_move;
    std::vector<uint16_t> u_edges_move;
    std::vector<uint16_t> d_edges_move;
    std::vector<uint16_t> ud_edges_move;  // only phase-2 move entries are filled
    std::vector<uint16_t> corners_move;

    // Conjugation tables, index 16*coord + s.
    std::vector<uint16_t> twist_conj;
    std::vector<uint16_t> ud_edges_conj;

    // Flip-slice classes, flipslice = 2048*slice + flip.
    std::vector<uint16_t> flipslice_classidx;
    std::vector<uint8_t> flipslice_sym;
    std::vector<uint32_t> flipslice_rep;

    // Corner classes.
    std::vector<uint16_t> corner_classidx;
    std::vector<uint8_t> corner_sym;
    std::vector<uint16_t> corner_rep;

    // Pruning tables.
    std::vector<uint32_t> phase1_prun;      // 2-bit packed, flipslice-class x twist
    std::vector<uint32_t> phase2_prun;      // 2-bit packed, corner-class x ud_edges (3 = distance >= 11)
    std::vector<int8_t> cornslice_depth;    // 24*corners + slice_sorted (< 24)
    std::vector<uint16_t> edgemerge;        // 24*u_edges + d_edges%24 -> ud_edges

    // Load every table file from `dir`, generating (and writing) any file that is missing or has
    // the wrong size. Files are raw native-endian arrays, compatible with the Python reference.
    // Progress messages go to `log` (pass nullptr for silence).
    static std::shared_ptr<const Tables> load_or_generate(const std::filesystem::path& dir,
                                                          std::ostream* log);

    // Build all tables in memory without touching the filesystem.
    static std::shared_ptr<const Tables> generate(std::ostream* log = nullptr);

    // Phase-1 pruning value (distance mod 3) of a phase-1 coordinate triple.
    uint32_t phase1_depth3(int flip, int slice, int twist) const;
    // Phase-2 pruning value (distance mod 3, or 3 for distance >= 11).
    uint32_t phase2_depth3(int corners, int ud_edges) const;

    // Exact distances.
    int get_depth_phase1(int flip, int slice, int twist) const;
    int get_depth_phase2(int corners, int ud_edges) const;
};

}  // namespace twophase
