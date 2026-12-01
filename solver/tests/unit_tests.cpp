// Tests that need no precomputed tables: cube model, coordinates, symmetries.

#include <algorithm>
#include <random>
#include <set>

#include "test_framework.hpp"
#include "twophase/twophase.hpp"

using namespace twophase;

namespace {

const std::string kReadmeCube = "DUUBULDBFBRDFFFBLURDBFDFDRFLDUDBLBRRRULBLUFDURBFRRULLL";

CubieCube superflip() {
    CubieCube c;
    c.eo.fill(1);
    return c;
}

template <class A>
std::string str(const A& a) {
    std::string s = "{";
    for (size_t i = 0; i < a.size(); ++i) s += (i ? "," : "") + std::to_string(a[i]);
    return s + "}";
}

}  // namespace

TEST(moves_have_order_four_and_inverses) {
    const CubieCube id;
    for (int face = 0; face < 6; ++face) {
        CubieCube c;
        for (int i = 0; i < 4; ++i) c.multiply(basic_move_cube(face));
        CHECK(c == id);
    }
    for (int m = 0; m < N_MOVE; ++m) {
        CubieCube c = move_cube(m);
        c.multiply(move_cube(inverse_move(m)));
        CHECK(c == id);
        CHECK(move_cube(m).inverse() == move_cube(inverse_move(m)));
    }
}

TEST(facelet_round_trip) {
    std::mt19937_64 rng(12345);
    for (int i = 0; i < 1000; ++i) {
        CubieCube c;
        c.randomize(rng);
        CHECK(!c.verify());
        const FaceCube fc = c.to_facelet_cube();
        CHECK(fc.to_cubie_cube() == c);
        FaceCube fc2;
        CHECK(!fc2.from_string(fc.to_string()));
        CHECK(fc2.to_cubie_cube() == c);
    }
    CHECK_EQ(FaceCube().to_string(), std::string("UUUUUUUUUFFFFFFFFFDDDDDDDDDBBBBBBBBBLLLLLLLLLRRRRRRRRR"));
}

TEST(to_2dstring_layout) {
    const std::string s = FaceCube().to_2dstring();
    CHECK_EQ(std::count(s.begin(), s.end(), '\n'), 12);
    CHECK_EQ(s.substr(0, 7), std::string("   UUU\n"));
    CHECK_EQ(s.substr(21, 10), std::string("LLLFFFRRR\n"));
    CHECK_EQ(s.substr(s.size() - 7), std::string("   BBB\n"));
}

TEST(coordinates_round_trip) {
    struct Coord {
        const char* name;
        int n;
        void (CubieCube::*set)(int);
        int (CubieCube::*get)() const;
    };
    const Coord coords[] = {
        {"twist", N_TWIST, &CubieCube::set_twist, &CubieCube::get_twist},
        {"flip", N_FLIP, &CubieCube::set_flip, &CubieCube::get_flip},
        {"slice", N_SLICE, &CubieCube::set_slice, &CubieCube::get_slice},
        {"slice_sorted", N_SLICE_SORTED, &CubieCube::set_slice_sorted, &CubieCube::get_slice_sorted},
        {"u_edges", N_SLICE_SORTED, &CubieCube::set_u_edges, &CubieCube::get_u_edges},
        {"d_edges", N_SLICE_SORTED, &CubieCube::set_d_edges, &CubieCube::get_d_edges},
        {"corners", N_CORNERS, &CubieCube::set_corners, &CubieCube::get_corners},
        {"ud_edges", N_UD_EDGES, &CubieCube::set_ud_edges, &CubieCube::get_ud_edges},
    };
    for (const auto& c : coords) {
        int bad = 0;
        for (int i = 0; i < c.n; ++i) {
            CubieCube cc;
            (cc.*c.set)(i);
            if ((cc.*c.get)() != i) ++bad;
        }
        if (bad) ::tf::fail(__FILE__, __LINE__, std::string(c.name) + " round trip mismatches: " + std::to_string(bad));
    }
}

TEST(coordinate_reference_vectors) {
    struct Row {
        int move;  // -1 = solved
        int twist, flip, slice, slice_sorted, u_edges, d_edges, corners, ud_edges;
    };
    const Row rows[] = {
        {-1, 0, 0, 0, 0, 1656, 0, 0, 0},
        {U1, 0, 0, 0, 0, 1662, 0, 6, 6},
        {R2, 0, 0, 0, 10, 834, 840, 9462, 42},
        {R1, 1494, 0, 367, 8824, 2496, 7920, 26692, -1},
        {F1, 1236, 550, 230, 5521, 9097, 5065, 354, -1},
    };
    for (const auto& r : rows) {
        CubieCube c;
        if (r.move >= 0) c.multiply(move_cube(r.move));
        CHECK_EQ(c.get_twist(), r.twist);
        CHECK_EQ(c.get_flip(), r.flip);
        CHECK_EQ(c.get_slice(), r.slice);
        CHECK_EQ(c.get_slice_sorted(), r.slice_sorted);
        CHECK_EQ(c.get_u_edges(), r.u_edges);
        CHECK_EQ(c.get_d_edges(), r.d_edges);
        CHECK_EQ(c.get_corners(), r.corners);
        CHECK_EQ(c.get_ud_edges(), r.ud_edges);  // -1 = guarded "undefined" outside H
    }
}

TEST(readme_cube) {
    FaceCube fc;
    CHECK(!fc.from_string(kReadmeCube));
    const CubieCube c = fc.to_cubie_cube();
    CHECK_EQ(str(c.cp), std::string("{4,6,7,0,2,3,5,1}"));
    CHECK_EQ(str(c.co), std::string("{2,0,0,0,1,1,0,2}"));
    CHECK_EQ(str(c.ep), std::string("{10,11,3,0,9,6,5,4,8,1,7,2}"));
    CHECK_EQ(str(c.eo), std::string("{1,0,1,0,0,0,1,1,0,1,0,1}"));
    CHECK_EQ(c.get_twist(), 1470);
    CHECK_EQ(c.get_flip(), 1306);
    CHECK_EQ(c.get_slice(), 474);
    CHECK_EQ(c.get_slice_sorted(), 11389);
    CHECK_EQ(c.get_u_edges(), 6738);
    CHECK_EQ(c.get_d_edges(), 3033);
    CHECK_EQ(c.get_corners(), 15667);
    CHECK_EQ(str(c.symmetries()), std::string("{0}"));
    CHECK(!c.verify());

    // The reference README's solution solves it.
    CubieCube s = c;
    s.apply_moves(parse_moves("L3 U1 B1 R2 F3 L1 F3 U2 L1 U3 B3 U2 B1 L2 F1 U2 R2 L2 B2"));
    CHECK(s == CubieCube{});
}

TEST(superflip_symmetries) {
    const std::vector<int> syms = superflip().symmetries();
    CHECK_EQ(syms.size(), size_t{96});
}

TEST(symmetry_tables) {
    const SymmetryData& sy = symmetry();
    const std::array<int, 48> inv = {0,  1,  6,  3,  4,  5,  2,  7,  8,  9,  10, 15, 12, 13, 14, 11,
                                     32, 41, 18, 19, 40, 33, 30, 31, 44, 37, 26, 27, 36, 45, 22, 23,
                                     16, 21, 46, 35, 28, 25, 38, 43, 20, 17, 42, 39, 24, 29, 34, 47};
    for (int i = 0; i < 48; ++i) CHECK_EQ(int{sy.inv_idx[i]}, inv[i]);

    auto conj = [&](int s) {
        std::string r;
        for (int m = 0; m < N_MOVE; ++m) r += (m ? " " : "") + move_name(sy.conj_move[N_MOVE * s + m]);
        return r;
    };
    CHECK_EQ(conj(16), std::string("F1 F2 F3 U1 U2 U3 R1 R2 R3 B1 B2 B3 D1 D2 D3 L1 L2 L3"));
    CHECK_EQ(conj(32), std::string("R1 R2 R3 F1 F2 F3 U1 U2 U3 L1 L2 L3 B1 B2 B3 D1 D2 D3"));
    CHECK_EQ(conj(1), std::string("U3 U2 U1 L3 L2 L1 F3 F2 F1 D3 D2 D1 R3 R2 R1 B3 B2 B1"));

    for (int s = 0; s < N_SYM; ++s) {
        std::set<int> seen;
        for (int m = 0; m < N_MOVE; ++m) {
            const int m2 = sy.conj_move[N_MOVE * s + m];
            seen.insert(m2);
            if (s < N_SYM_D4h && is_phase2_move(m)) CHECK(is_phase2_move(m2));
        }
        CHECK_EQ(seen.size(), size_t{18});
    }
}

TEST(verify_errors) {
    CubieCube c;
    c.ep[0] = -1;
    CHECK_EQ(c.verify().value_or(""), std::string("Error: Some edges are undefined."));
    c = CubieCube{};
    c.ep[0] = 1;
    CHECK_EQ(c.verify().value_or(""), std::string("Error: Some edges are undefined."));
    c = CubieCube{};
    c.eo[0] = 1;
    CHECK_EQ(c.verify().value_or(""), std::string("Error: Total edge flip is wrong."));
    c = CubieCube{};
    c.cp[3] = -1;
    CHECK_EQ(c.verify().value_or(""), std::string("Error: Some corners are undefined."));
    c = CubieCube{};
    c.co[0] = 1;
    CHECK_EQ(c.verify().value_or(""), std::string("Error: Total corner twist is wrong."));
    c = CubieCube{};
    std::swap(c.ep[0], c.ep[1]);
    CHECK_EQ(c.verify().value_or(""), std::string("Error: Wrong edge and corner parity"));
}

TEST(from_string_errors) {
    FaceCube fc;
    const std::string solved = FaceCube().to_string();
    CHECK_EQ(fc.from_string("UUU").value_or(""),
             std::string("Error: Cube definition string UUU contains less than 54 facelets."));
    CHECK_EQ(fc.from_string(solved + "U").value_or(""),
             "Error: Cube definition string " + solved + "U contains more than 54 facelets.");
    std::string bad = solved;
    bad[0] = 'R';
    CHECK_EQ(fc.from_string(bad).value_or(""),
             "Error: Cube definition string " + bad + " does not contain exactly 9 facelets of each color.");
    bad[0] = 'x';  // ignored character: not counted
    CHECK(fc.from_string(bad).has_value());
}

TEST(parse_moves_formats) {
    CHECK(parse_moves("R2 U1 F3 (3f)") == (std::vector<int>{R2, U1, F3}));
    CHECK(parse_moves("(0f)").empty());
    CHECK(parse_moves("R U' F2") == (std::vector<int>{R1, U3, F2}));
    bool threw = false;
    try {
        parse_moves("X1");
    } catch (const std::invalid_argument&) {
        threw = true;
    }
    CHECK(threw);
}

TEST_MAIN()
