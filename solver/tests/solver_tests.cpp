// Tests that need the full tables. Tables are loaded from (or generated into)
// $TWOPHASE_TABLE_DIR, default ./twophase.

#include <algorithm>
#include <chrono>
#include <iostream>
#include <random>

#include "test_framework.hpp"
#include "twophase/twophase.hpp"

using namespace twophase;

namespace {

const Solver& solver() {
    static const Solver s(Tables::load_or_generate(default_table_dir(), &std::cerr));
    return s;
}

const Tables& tables() { return solver().tables(); }

std::string to_string(const CubieCube& c) { return c.to_facelet_cube().to_string(); }

bool solves(const std::string& cube, const std::string& solution) {
    FaceCube fc;
    if (fc.from_string(cube)) return false;
    CubieCube c = fc.to_cubie_cube();
    c.apply_moves(parse_moves(solution));
    return c == CubieCube{};
}

int length(const std::string& solution) { return static_cast<int>(parse_moves(solution).size()); }

}  // namespace

TEST(table_sizes_and_class_counts) {
    const Tables& t = tables();
    CHECK_EQ(t.flipslice_rep.size(), size_t{N_FLIPSLICE_CLASS});
    CHECK_EQ(t.corner_rep.size(), size_t{N_CORNERS_CLASS});
    CHECK_EQ(*std::max_element(t.flipslice_classidx.begin(), t.flipslice_classidx.end()), N_FLIPSLICE_CLASS - 1);
    CHECK_EQ(*std::max_element(t.corner_classidx.begin(), t.corner_classidx.end()), N_CORNERS_CLASS - 1);
    CHECK_EQ(t.phase1_prun.size(), N_PHASE1_PRUN_WORDS);
    CHECK_EQ(t.phase2_prun.size(), N_PHASE2_PRUN_WORDS);
}

TEST(class_representatives_are_consistent) {
    // S_s * x * S_s^-1 = rep[class(x)] for a sample of flip-slice coordinates.
    const Tables& t = tables();
    const SymmetryData& sy = symmetry();
    for (uint32_t fs = 0; fs < uint32_t{N_FLIP} * N_SLICE; fs += 997) {
        CubieCube c;
        c.set_slice(static_cast<int>(fs / N_FLIP));
        c.set_flip(static_cast<int>(fs % N_FLIP));
        const int s = t.flipslice_sym[fs];
        CubieCube ss = sy.sym_cube[s];
        ss.edge_multiply(c);
        ss.edge_multiply(sy.sym_cube[sy.inv_idx[s]]);
        CHECK_EQ(uint32_t(N_FLIP * ss.get_slice() + ss.get_flip()), t.flipslice_rep[t.flipslice_classidx[fs]]);
    }
}

TEST(pruning_sanity) {
    const Tables& t = tables();
    uint64_t unfilled = 0;
    for (uint64_t i = 0; i < N_PHASE1_PRUN_ENTRIES; ++i)
        if (prun_get(t.phase1_prun.data(), i) == 3) ++unfilled;
    CHECK_EQ(unfilled, uint64_t{0});
    CHECK(std::none_of(t.cornslice_depth.begin(), t.cornslice_depth.end(), [](int8_t d) { return d < 0; }));

    CubieCube sf;
    sf.eo.fill(1);
    const int d = t.get_depth_phase1(sf.get_flip(), sf.get_slice(), sf.get_twist());
    std::cout << "  superflip phase-1 depth: " << d << "\n";
    CHECK(d > 0 && d <= 12);
    CHECK_EQ(t.get_depth_phase1(0, 0, 0), 0);
    CHECK_EQ(t.get_depth_phase2(0, 0), 0);
}

TEST(exact_depths_match_short_scrambles) {
    // Single moves have phase-1 depth 1 (R, F, L, B quarter turns) or 0 (phase-2 moves).
    const Tables& t = tables();
    for (int m = 0; m < N_MOVE; ++m) {
        CubieCube c;
        c.apply_move(m);
        const int d1 = t.get_depth_phase1(c.get_flip(), c.get_slice(), c.get_twist());
        CHECK_EQ(d1, is_phase2_move(m) ? 0 : 1);
        if (is_phase2_move(m)) CHECK_EQ(t.get_depth_phase2(c.get_corners(), c.get_ud_edges()), 1);
    }
}

TEST(edgemerge_matches_direct_computation) {
    const Tables& t = tables();
    std::mt19937_64 rng(7);
    for (int i = 0; i < 2000; ++i) {
        CubieCube c;
        for (int k = 0; k < 30; ++k) c.apply_move(kPhase2Moves[rng() % kPhase2Moves.size()]);
        CHECK_EQ(int{t.edgemerge[N_PERM_4 * c.get_u_edges() + c.get_d_edges() % N_PERM_4]}, c.get_ud_edges());
    }
}

TEST(solved_cube) { CHECK_EQ(solver().solve(FaceCube().to_string()), std::string("(0f)")); }

TEST(single_move_with_antisymmetry) {
    CubieCube c;
    c.apply_move(U1);
    CHECK_EQ(solver().solve(to_string(c)), std::string("U3 (1f)"));
    c = CubieCube{};
    c.apply_move(R2);
    CHECK_EQ(solver().solve(to_string(c)), std::string("R2 (1f)"));
}

TEST(error_strings) {
    CHECK_EQ(solver().solve("UUU"), std::string("Error: Cube definition string UUU contains less than 54 facelets."));
    CubieCube c;
    c.co[0] = 1;
    c.co[1] = 2;
    std::swap(c.cp[0], c.cp[1]);
    CHECK_EQ(solver().solve(to_string(c)), std::string("Error: Wrong edge and corner parity"));
    CHECK_EQ(solver().solveto("UUU", FaceCube().to_string()).substr(0, 17), std::string("first cube Error:"));
    CHECK_EQ(solver().solveto(FaceCube().to_string(), "UUU").substr(0, 18), std::string("second cube Error:"));
}

TEST(readme_cube_solution) {
    const std::string cube = "DUUBULDBFRBFRRULLLBRDFFFBLURDBFDFDRFRULBLUFDURRBLBDUDL";
    const std::string sol = solver().solve(cube, 19, 2.0);
    std::cout << "  " << sol << "\n";
    CHECK(solves(cube, sol));
    CHECK(length(sol) <= 19);
}

TEST(symmetric_cubes) {
    CubieCube sf;
    sf.eo.fill(1);
    const std::string sol = solver().solve(to_string(sf), 20, 10.0);
    std::cout << "  superflip: " << sol << "\n";
    CHECK(solves(to_string(sf), sol));

    // A cube with 3-fold symmetry about the URF-DBL diagonal.
    bool found = false;
    for (int a = 1; a <= 2 && !found; ++a) {
        CubieCube c;
        c.co[URF] = static_cast<int8_t>(a);
        c.co[DBL] = static_cast<int8_t>(3 - a);
        const auto syms = c.symmetries();
        if (std::none_of(syms.begin(), syms.end(), [](int s) { return s == 16 || s == 20 || s == 24 || s == 28; }))
            continue;
        found = true;
        const std::string s = solver().solve(to_string(c), 20, 3.0);
        std::cout << "  3-fold symmetric: " << s << "\n";
        CHECK(solves(to_string(c), s));
    }
    CHECK(found);
}

TEST(random_cubes) {
    std::mt19937_64 rng(2024);
    double worst = 0;
    int total = 0;
    const int n = 200;
    for (int i = 0; i < n; ++i) {
        CubieCube c;
        c.randomize(rng);
        const std::string cube = to_string(c);
        const auto t0 = std::chrono::steady_clock::now();
        const std::string sol = solver().solve(cube, 20, 3.0);
        const double dt = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
        worst = std::max(worst, dt);
        if (!solves(cube, sol)) ::tf::fail(__FILE__, __LINE__, cube + " -> " + sol);
        if (dt < 3.0) CHECK(length(sol) <= 20);
        total += length(sol);
    }
    std::cout << "  average length " << static_cast<double>(total) / n << ", worst time " << worst << " s\n";
}

TEST(solveto_round_trip) {
    std::mt19937_64 rng(99);
    for (int i = 0; i < 20; ++i) {
        CubieCube a, g;
        a.randomize(rng);
        g.randomize(rng);
        const std::string sol = solver().solveto(to_string(a), to_string(g), 20, 3.0);
        a.apply_moves(parse_moves(sol));
        CHECK(a == g);
    }
}

TEST_MAIN()
