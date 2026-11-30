#include "twophase/cubiecube.hpp"

#include "twophase/enums.hpp"
#include "twophase/facecube.hpp"
#include "twophase/symmetry.hpp"

namespace twophase {

namespace {

// Array helpers
template <class T>
void rotate_right(T* a, int l, int r) {
    const T t = a[r];
    for (int i = r; i > l; --i) a[i] = a[i - 1];
    a[l] = t;
}

template <class T>
void rotate_left(T* a, int l, int r) {
    const T t = a[l];
    for (int i = l; i < r; ++i) a[i] = a[i + 1];
    a[r] = t;
}

struct Binomial {
    int c[13][13] = {};
    constexpr Binomial() {
        for (int n = 0; n <= 12; ++n) {
            c[n][0] = 1;
            for (int k = 1; k <= n; ++k) c[n][k] = c[n - 1][k - 1] + (k <= n - 1 ? c[n - 1][k] : 0);
        }
    }
};
constexpr Binomial kBinomial;

// Combination index + permutation rank of the four edges lo..lo+3 within ep (
// "slice_sorted (get)"). Returns -1 if the four edges are not all present.
int get_four_edges(const std::array<int8_t, 12>& ep, int lo) {
    int a = 0, x = 0;
    int8_t edge4[4] = {};
    for (int j = 11; j >= 0; --j) {
        if (ep[j] >= lo && ep[j] <= lo + 3) {
            a += kBinomial.c[11 - j][x + 1];
            edge4[3 - x] = ep[j];
            ++x;
        }
    }
    if (x != 4) return -1;
    int b = 0;
    for (int j = 3; j > 0; --j) {
        int k = 0;
        while (edge4[j] != j + lo) {
            rotate_left(edge4, 0, j);
            ++k;
        }
        b = (j + 1) * b + k;
    }
    return N_PERM_4 * a + b;
}

// The generic placement routine of set_slice / set_slice_sorted.
void set_four_edges(std::array<int8_t, 12>& ep, int idx, std::array<int8_t, 4> slice_edge,
                    const std::array<int8_t, 8>& other_edge) {
    int b = idx % N_PERM_4;
    int a = idx / N_PERM_4;
    ep.fill(-1);
    for (int j = 1; j < 4; ++j) {
        int k = b % (j + 1);
        b /= j + 1;
        while (k-- > 0) rotate_right(slice_edge.data(), 0, j);
    }
    int x = 4;
    for (int j = 0; j < 12 && x > 0; ++j) {
        if (a - kBinomial.c[11 - j][x] >= 0) {
            ep[j] = slice_edge[4 - x];
            a -= kBinomial.c[11 - j][x];
            --x;
        }
    }
    x = 0;
    for (int j = 0; j < 12; ++j) {
        if (ep[j] == -1) ep[j] = other_edge[x++];
    }
}

// ep rotated right by 4: result[i] = ep[(i+8)%12].
std::array<int8_t, 12> rotated_right4(const std::array<int8_t, 12>& ep) {
    std::array<int8_t, 12> r;
    for (int i = 0; i < 12; ++i) r[i] = ep[(i + 8) % 12];
    return r;
}

void rotate_left4(std::array<int8_t, 12>& ep) {
    const std::array<int8_t, 12> tmp = ep;
    for (int i = 0; i < 12; ++i) ep[i] = tmp[(i + 4) % 12];
}

template <size_t N>
int perm_rank(std::array<int8_t, N> perm, int n) {
    int b = 0;
    for (int j = n - 1; j > 0; --j) {
        int k = 0;
        while (perm[j] != j) {
            rotate_left(perm.data(), 0, j);
            ++k;
        }
        b = (j + 1) * b + k;
    }
    return b;
}

// Basic moves
// clang-format off
const CubieCube kBasicMoves[6] = {
    // U
    {{UBR, URF, UFL, ULB, DFR, DLF, DBL, DRB}, {0, 0, 0, 0, 0, 0, 0, 0},
     {UB, UR, UF, UL, DR, DF, DL, DB, FR, FL, BL, BR}, {0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0}},
    // R
    {{DFR, UFL, ULB, URF, DRB, DLF, DBL, UBR}, {2, 0, 0, 1, 1, 0, 0, 2},
     {FR, UF, UL, UB, BR, DF, DL, DB, DR, FL, BL, UR}, {0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0}},
    // F
    {{UFL, DLF, ULB, UBR, URF, DFR, DBL, DRB}, {1, 2, 0, 0, 2, 1, 0, 0},
     {UR, FL, UL, UB, DR, FR, DL, DB, UF, DF, BL, BR}, {0, 1, 0, 0, 0, 1, 0, 0, 1, 1, 0, 0}},
    // D
    {{URF, UFL, ULB, UBR, DLF, DBL, DRB, DFR}, {0, 0, 0, 0, 0, 0, 0, 0},
     {UR, UF, UL, UB, DF, DL, DB, DR, FR, FL, BL, BR}, {0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0}},
    // L
    {{URF, ULB, DBL, UBR, DFR, UFL, DLF, DRB}, {0, 1, 2, 0, 0, 2, 1, 0},
     {UR, UF, BL, UB, DR, DF, FL, DB, FR, UL, DL, BR}, {0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0}},
    // B
    {{URF, UFL, UBR, DRB, DFR, DLF, ULB, DBL}, {0, 0, 1, 2, 0, 0, 2, 1},
     {UR, UF, UL, BR, DR, DF, DL, BL, FR, FL, UB, DB}, {0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 1, 1}},
};
// clang-format on

struct MoveCubes {
    CubieCube m[N_MOVE];
    MoveCubes() {
        for (int face = 0; face < 6; ++face) {
            CubieCube cc;
            for (int k = 0; k < 3; ++k) {
                cc.multiply(kBasicMoves[face]);
                m[3 * face + k] = cc;
            }
        }
    }
};

}  // namespace

int c_nk(int n, int k) {
    if (n < 0 || k < 0 || n > 12 || k > 12) return 0;
    return kBinomial.c[n][k];
}

const CubieCube& basic_move_cube(int face) { return kBasicMoves[face]; }

const CubieCube& move_cube(int m) {
    static const MoveCubes cubes;
    return cubes.m[m];
}

void CubieCube::corner_multiply(const CubieCube& b) {
    std::array<int8_t, 8> c_perm, c_ori;
    for (int c = 0; c < 8; ++c) {
        c_perm[c] = cp[b.cp[c]];
        const int oa = co[b.cp[c]];
        const int ob = b.co[c];
        int o;
        if (oa < 3 && ob < 3) {  // regular * regular
            o = oa + ob;
            if (o >= 3) o -= 3;
        } else if (oa < 3 && ob >= 3) {  // regular * mirrored
            o = oa + ob;
            if (o >= 6) o -= 3;
        } else if (oa >= 3 && ob < 3) {  // mirrored * regular
            o = oa - ob;
            if (o < 3) o += 3;
        } else {  // mirrored * mirrored
            o = oa - ob;
            if (o < 0) o += 3;
        }
        c_ori[c] = static_cast<int8_t>(o);
    }
    cp = c_perm;
    co = c_ori;
}

void CubieCube::edge_multiply(const CubieCube& b) {
    std::array<int8_t, 12> e_perm, e_ori;
    for (int e = 0; e < 12; ++e) {
        e_perm[e] = ep[b.ep[e]];
        e_ori[e] = static_cast<int8_t>((b.eo[e] + eo[b.ep[e]]) % 2);
    }
    ep = e_perm;
    eo = e_ori;
}

void CubieCube::apply_move(int m) { multiply(move_cube(m)); }

CubieCube CubieCube::inverse() const {
    CubieCube d;
    for (int e = 0; e < 12; ++e) d.ep[ep[e]] = static_cast<int8_t>(e);
    for (int e = 0; e < 12; ++e) d.eo[e] = eo[d.ep[e]];
    for (int c = 0; c < 8; ++c) d.cp[cp[c]] = static_cast<int8_t>(c);
    for (int c = 0; c < 8; ++c) {
        const int o = co[d.cp[c]];
        d.co[c] = static_cast<int8_t>(o >= 3 ? o : (3 - o) % 3);
    }
    return d;
}

int CubieCube::corner_parity() const {
    int s = 0;
    for (int i = 7; i > 0; --i)
        for (int j = i - 1; j >= 0; --j)
            if (cp[j] > cp[i]) ++s;
    return s % 2;
}

int CubieCube::edge_parity() const {
    int s = 0;
    for (int i = 11; i > 0; --i)
        for (int j = i - 1; j >= 0; --j)
            if (ep[j] > ep[i]) ++s;
    return s % 2;
}

std::vector<int> CubieCube::symmetries() const {
    const SymmetryData& sy = symmetry();
    std::vector<int> s;
    for (int j = 0; j < N_SYM; ++j) {
        CubieCube c = sy.sym_cube[j];
        c.multiply(*this);
        c.multiply(sy.sym_cube[sy.inv_idx[j]]);
        if (c == *this) s.push_back(j);
        if (c.inverse() == *this) s.push_back(j + N_SYM);
    }
    return s;
}

std::optional<std::string> CubieCube::verify() const {
    int edge_count[12] = {};
    for (int i = 0; i < 12; ++i) {
        if (ep[i] < 0 || ep[i] >= 12) return "Error: Some edges are undefined.";
        ++edge_count[ep[i]];
    }
    for (int c : edge_count)
        if (c != 1) return "Error: Some edges are undefined.";

    int s = 0;
    for (int8_t o : eo) s += o;
    if (s % 2 != 0) return "Error: Total edge flip is wrong.";

    int corner_count[8] = {};
    for (int i = 0; i < 8; ++i) {
        if (cp[i] < 0 || cp[i] >= 8) return "Error: Some corners are undefined.";
        ++corner_count[cp[i]];
    }
    for (int c : corner_count)
        if (c != 1) return "Error: Some corners are undefined.";

    s = 0;
    for (int8_t o : co) s += o;
    if (s % 3 != 0) return "Error: Total corner twist is wrong.";

    if (edge_parity() != corner_parity()) return "Error: Wrong edge and corner parity";
    return std::nullopt;
}

FaceCube CubieCube::to_facelet_cube() const {
    FaceCube fc;
    for (int i = 0; i < 8; ++i) {
        const int j = cp[i];
        const int ori = co[i];
        for (int k = 0; k < 3; ++k) fc.f[cornerFacelet[i][(k + ori) % 3]] = cornerColor[j][k];
    }
    for (int i = 0; i < 12; ++i) {
        const int j = ep[i];
        const int ori = eo[i];
        for (int k = 0; k < 2; ++k) fc.f[edgeFacelet[i][(k + ori) % 2]] = edgeColor[j][k];
    }
    return fc;
}

void CubieCube::randomize(std::mt19937_64& rng) {
    set_edges(std::uniform_int_distribution<int64_t>(0, 479001600 - 1)(rng));  // 12!
    const int p = edge_parity();
    std::uniform_int_distribution<int> corners(0, N_CORNERS - 1);
    do {
        set_corners(corners(rng));
    } while (corner_parity() != p);
    set_flip(std::uniform_int_distribution<int>(0, N_FLIP - 1)(rng));
    set_twist(std::uniform_int_distribution<int>(0, N_TWIST - 1)(rng));
}

// ---------------------------------------------------------------------------------------------
// Coordinates

int CubieCube::get_twist() const {
    int r = 0;
    for (int i = URF; i < DRB; ++i) r = 3 * r + co[i];
    return r;
}

void CubieCube::set_twist(int twist) {
    int par = 0;
    for (int i = DRB - 1; i >= URF; --i) {
        co[i] = static_cast<int8_t>(twist % 3);
        par += co[i];
        twist /= 3;
    }
    co[DRB] = static_cast<int8_t>((3 - par % 3) % 3);
}

int CubieCube::get_flip() const {
    int r = 0;
    for (int i = UR; i < BR; ++i) r = 2 * r + eo[i];
    return r;
}

void CubieCube::set_flip(int flip) {
    int par = 0;
    for (int i = BR - 1; i >= UR; --i) {
        eo[i] = static_cast<int8_t>(flip % 2);
        par += eo[i];
        flip /= 2;
    }
    eo[BR] = static_cast<int8_t>((2 - par % 2) % 2);
}

int CubieCube::get_slice() const {
    int a = 0, x = 0;
    for (int j = BR; j >= UR; --j) {
        if (ep[j] >= FR && ep[j] <= BR) {
            a += kBinomial.c[11 - j][x + 1];
            ++x;
        }
    }
    return a;
}

void CubieCube::set_slice(int idx) {
    set_four_edges(ep, N_PERM_4 * idx, {FR, FL, BL, BR}, {UR, UF, UL, UB, DR, DF, DL, DB});
}

int CubieCube::get_slice_sorted() const { return get_four_edges(ep, FR); }

void CubieCube::set_slice_sorted(int idx) {
    set_four_edges(ep, idx, {FR, FL, BL, BR}, {UR, UF, UL, UB, DR, DF, DL, DB});
}

int CubieCube::get_u_edges() const { return get_four_edges(rotated_right4(ep), UR); }

void CubieCube::set_u_edges(int idx) {
    set_four_edges(ep, idx, {UR, UF, UL, UB}, {DR, DF, DL, DB, FR, FL, BL, BR});
    rotate_left4(ep);
}

int CubieCube::get_d_edges() const { return get_four_edges(rotated_right4(ep), DR); }

void CubieCube::set_d_edges(int idx) {
    set_four_edges(ep, idx, {DR, DF, DL, DB}, {FR, FL, BL, BR, UR, UF, UL, UB});
    rotate_left4(ep);
}

int CubieCube::get_corners() const { return perm_rank(cp, 8); }

void CubieCube::set_corners(int idx) {
    for (int i = 0; i < 8; ++i) cp[i] = static_cast<int8_t>(i);
    for (int j = 0; j < 8; ++j) {
        int k = idx % (j + 1);
        idx /= j + 1;
        while (k-- > 0) rotate_right(cp.data(), 0, j);
    }
}

int CubieCube::get_ud_edges() const {
    std::array<int8_t, 8> perm;
    unsigned seen = 0;
    for (int i = 0; i < 8; ++i) {
        if (ep[i] < 0 || ep[i] >= 8) return -1;  // not in H: undefined (the Python code hangs)
        perm[i] = ep[i];
        seen |= 1u << ep[i];
    }
    if (seen != 0xFF) return -1;
    return perm_rank(perm, 8);
}

void CubieCube::set_ud_edges(int idx) {
    for (int i = 0; i < 8; ++i) ep[i] = static_cast<int8_t>(i);
    for (int j = 0; j < 8; ++j) {
        int k = idx % (j + 1);
        idx /= j + 1;
        while (k-- > 0) rotate_right(ep.data(), 0, j);
    }
}

void CubieCube::set_edges(int64_t idx) {
    for (int i = 0; i < 12; ++i) ep[i] = static_cast<int8_t>(i);
    for (int j = 0; j < 12; ++j) {
        int64_t k = idx % (j + 1);
        idx /= j + 1;
        while (k-- > 0) rotate_right(ep.data(), 0, j);
    }
}

}  // namespace twophase
