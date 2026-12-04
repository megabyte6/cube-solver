#include "twophase/tables.hpp"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdlib>
#include <fstream>
#include <functional>
#include <ostream>
#include <stdexcept>
#include <string>
#include <system_error>
#include <thread>

#include "twophase/cubiecube.hpp"
#include "twophase/symmetry.hpp"

namespace twophase {

namespace fs = std::filesystem;

namespace {

constexpr uint16_t INVALID = 65535;

// ---------------------------------------------------------------------------------------------
// Logging / threading helpers

class Logger {
   public:
    explicit Logger(std::ostream* os) : os_(os) {}
    template <class... Args>
    void operator()(const Args&... args) const {
        if (!os_) return;
        ((*os_) << ... << args) << std::endl;
    }

   private:
    std::ostream* os_;
};

// Threads used for table generation: $TWOPHASE_THREADS if set, else all cores.
unsigned worker_count() {
    if (const char* env = std::getenv("TWOPHASE_THREADS")) {
        const long v = std::strtol(env, nullptr, 10);
        if (v > 0) return static_cast<unsigned>(v);
    }
    const unsigned n = std::thread::hardware_concurrency();
    return n == 0 ? 1 : n;
}

// Run f(begin, end) over [0, n) in chunks on all cores; returns the sum of f's results.
uint64_t parallel_chunks(uint32_t n, uint32_t chunk, const std::function<uint64_t(uint32_t, uint32_t)>& f) {
    std::atomic<uint32_t> next{0};
    std::atomic<uint64_t> total{0};
    auto work = [&] {
        uint64_t local = 0;
        for (;;) {
            const uint32_t b = next.fetch_add(chunk, std::memory_order_relaxed);
            if (b >= n) break;
            local += f(b, std::min(n, b + chunk));
        }
        total.fetch_add(local, std::memory_order_relaxed);
    };
    const unsigned nthreads = worker_count();
    std::vector<std::thread> threads;
    threads.reserve(nthreads - 1);
    for (unsigned i = 1; i < nthreads; ++i) threads.emplace_back(work);
    work();
    for (auto& t : threads) t.join();
    return total.load();
}

// Concurrent access to 2-bit packed tables during BFS generation. Within one BFS pass every write
// changes an entry from 3 ("unfilled") to the same value v, so a relaxed fetch_and is sufficient,
// and racy reads cannot change the outcome (see fill_* below).
inline uint32_t atomic_word(uint32_t* t, uint64_t ix) {
    return std::atomic_ref<uint32_t>(t[ix >> 4]).load(std::memory_order_relaxed);
}
inline uint32_t atomic_get(uint32_t* t, uint64_t ix) { return (atomic_word(t, ix) >> ((ix & 15) * 2)) & 3; }
// Change entry ix from 3 to v. Returns true if this call performed the transition.
inline bool atomic_set_from3(uint32_t* t, uint64_t ix, uint32_t v) {
    const unsigned sh = static_cast<unsigned>(ix & 15) * 2;
    const uint32_t old =
        std::atomic_ref<uint32_t>(t[ix >> 4]).fetch_and(~((3u ^ v) << sh), std::memory_order_relaxed);
    return ((old >> sh) & 3) == 3;
}

// ---------------------------------------------------------------------------------------------
// Move tables

std::vector<uint16_t> build_move_table(int n, bool corners, void (CubieCube::*set)(int),
                                       int (CubieCube::*get)() const, bool phase2_only = false) {
    std::vector<uint16_t> t(static_cast<size_t>(n) * N_MOVE, 0);
    CubieCube a;
    for (int i = 0; i < n; ++i) {
        (a.*set)(i);
        for (int j = 0; j < 6; ++j) {
            for (int k = 0; k < 3; ++k) {
                if (corners)
                    a.corner_multiply(basic_move_cube(j));
                else
                    a.edge_multiply(basic_move_cube(j));
                if (phase2_only && !is_phase2_move(3 * j + k)) continue;
                t[static_cast<size_t>(N_MOVE) * i + 3 * j + k] = static_cast<uint16_t>((a.*get)());
            }
            if (corners)
                a.corner_multiply(basic_move_cube(j));
            else
                a.edge_multiply(basic_move_cube(j));
        }
    }
    return t;
}

// ---------------------------------------------------------------------------------------------
// Conjugation tables

std::vector<uint16_t> build_twist_conj() {
    const SymmetryData& sy = symmetry();
    std::vector<uint16_t> t(static_cast<size_t>(N_TWIST) * N_SYM_D4h);
    CubieCube cc;
    for (int i = 0; i < N_TWIST; ++i) {
        cc.set_twist(i);
        for (int s = 0; s < N_SYM_D4h; ++s) {
            CubieCube ss = sy.sym_cube[s];
            ss.corner_multiply(cc);
            ss.corner_multiply(sy.sym_cube[sy.inv_idx[s]]);
            t[static_cast<size_t>(N_SYM_D4h) * i + s] = static_cast<uint16_t>(ss.get_twist());
        }
    }
    return t;
}

std::vector<uint16_t> build_ud_edges_conj() {
    const SymmetryData& sy = symmetry();
    std::vector<uint16_t> t(static_cast<size_t>(N_UD_EDGES) * N_SYM_D4h);
    CubieCube cc;
    for (int i = 0; i < N_UD_EDGES; ++i) {
        cc.set_ud_edges(i);
        for (int s = 0; s < N_SYM_D4h; ++s) {
            CubieCube ss = sy.sym_cube[s];
            ss.edge_multiply(cc);
            ss.edge_multiply(sy.sym_cube[sy.inv_idx[s]]);
            t[static_cast<size_t>(N_SYM_D4h) * i + s] = static_cast<uint16_t>(ss.get_ud_edges());
        }
    }
    return t;
}

// ---------------------------------------------------------------------------------------------
// Symmetry classes

void build_flipslice_classes(Tables& t) {
    const SymmetryData& sy = symmetry();
    const size_t n = static_cast<size_t>(N_FLIP) * N_SLICE;
    t.flipslice_classidx.assign(n, INVALID);
    t.flipslice_sym.assign(n, 0);
    t.flipslice_rep.assign(N_FLIPSLICE_CLASS, 0);

    uint32_t classidx = 0;
    CubieCube cc;
    for (int slc = 0; slc < N_SLICE; ++slc) {
        cc.set_slice(slc);
        for (int flip = 0; flip < N_FLIP; ++flip) {
            cc.set_flip(flip);
            const uint32_t idx = static_cast<uint32_t>(N_FLIP * slc + flip);
            if (t.flipslice_classidx[idx] != INVALID) continue;
            if (classidx >= N_FLIPSLICE_CLASS) throw std::logic_error("too many flip-slice classes");
            t.flipslice_classidx[idx] = static_cast<uint16_t>(classidx);
            t.flipslice_sym[idx] = 0;
            t.flipslice_rep[classidx] = idx;
            for (int s = 0; s < N_SYM_D4h; ++s) {
                CubieCube ss = sy.sym_cube[sy.inv_idx[s]];
                ss.edge_multiply(cc);
                ss.edge_multiply(sy.sym_cube[s]);
                const size_t idx_new = static_cast<size_t>(N_FLIP) * ss.get_slice() + ss.get_flip();
                if (t.flipslice_classidx[idx_new] == INVALID) {
                    t.flipslice_classidx[idx_new] = static_cast<uint16_t>(classidx);
                    t.flipslice_sym[idx_new] = static_cast<uint8_t>(s);
                }
            }
            ++classidx;
        }
    }
    if (classidx != N_FLIPSLICE_CLASS) throw std::logic_error("wrong number of flip-slice classes");
}

void build_corner_classes(Tables& t) {
    const SymmetryData& sy = symmetry();
    t.corner_classidx.assign(N_CORNERS, INVALID);
    t.corner_sym.assign(N_CORNERS, 0);
    t.corner_rep.assign(N_CORNERS_CLASS, 0);

    uint32_t classidx = 0;
    CubieCube cc;
    for (int cp = 0; cp < N_CORNERS; ++cp) {
        if (t.corner_classidx[cp] != INVALID) continue;
        if (classidx >= N_CORNERS_CLASS) throw std::logic_error("too many corner classes");
        cc.set_corners(cp);
        t.corner_classidx[cp] = static_cast<uint16_t>(classidx);
        t.corner_sym[cp] = 0;
        t.corner_rep[classidx] = static_cast<uint16_t>(cp);
        for (int s = 0; s < N_SYM_D4h; ++s) {
            CubieCube ss = sy.sym_cube[sy.inv_idx[s]];
            ss.corner_multiply(cc);
            ss.corner_multiply(sy.sym_cube[s]);
            const int cp_new = ss.get_corners();
            if (t.corner_classidx[cp_new] == INVALID) {
                t.corner_classidx[cp_new] = static_cast<uint16_t>(classidx);
                t.corner_sym[cp_new] = static_cast<uint8_t>(s);
            }
        }
        ++classidx;
    }
    if (classidx != N_CORNERS_CLASS) throw std::logic_error("wrong number of corner classes");
}

// Self-symmetry bitmasks
std::vector<uint16_t> build_fs_sym(const Tables& t) {
    const SymmetryData& sy = symmetry();
    std::vector<uint16_t> r(N_FLIPSLICE_CLASS, 0);
    CubieCube cc;
    for (int i = 0; i < N_FLIPSLICE_CLASS; ++i) {
        const uint32_t rep = t.flipslice_rep[i];
        const int slc = static_cast<int>(rep / N_FLIP), flip = static_cast<int>(rep % N_FLIP);
        cc.set_slice(slc);
        cc.set_flip(flip);
        for (int s = 0; s < N_SYM_D4h; ++s) {
            CubieCube ss = sy.sym_cube[s];
            ss.edge_multiply(cc);
            ss.edge_multiply(sy.sym_cube[sy.inv_idx[s]]);
            if (ss.get_slice() == slc && ss.get_flip() == flip) r[i] |= static_cast<uint16_t>(1u << s);
        }
    }
    return r;
}

std::vector<uint16_t> build_c_sym(const Tables& t) {
    const SymmetryData& sy = symmetry();
    std::vector<uint16_t> r(N_CORNERS_CLASS, 0);
    CubieCube cc;
    for (int i = 0; i < N_CORNERS_CLASS; ++i) {
        const int rep = t.corner_rep[i];
        cc.set_corners(rep);
        for (int s = 0; s < N_SYM_D4h; ++s) {
            CubieCube ss = sy.sym_cube[s];
            ss.corner_multiply(cc);
            ss.corner_multiply(sy.sym_cube[sy.inv_idx[s]]);
            if (ss.get_corners() == rep) r[i] |= static_cast<uint16_t>(1u << s);
        }
    }
    return r;
}

// ---------------------------------------------------------------------------------------------
// Phase-1 pruning table
//
// Same BFS as the Python reference, parallelised over flip-slice classes. During a pass every
// write turns an entry from 3 into (depth+1)%3. That value is never the one a pass matches on
// (depth%3), and in backward mode only the thread scanning an entry writes it, so racing reads
// cannot change any decision. The result is the exact distance mod 3 for every entry no matter
// how threads interleave, i.e. byte-identical to the single-threaded reference.

void build_phase1_prun(Tables& t, const Logger& log) {
    const std::vector<uint16_t> fs_sym = build_fs_sym(t);
    t.phase1_prun.assign(N_PHASE1_PRUN_WORDS, 0xFFFFFFFFu);
    uint32_t* tab = t.phase1_prun.data();

    prun_set(tab, 0, 0);
    uint64_t done = 1;
    int depth = 0;
    bool backsearch = false;
    log("  phase1_prun depth 0: ", done, "/", N_PHASE1_PRUN_ENTRIES);

    while (done != N_PHASE1_PRUN_ENTRIES) {
        const uint32_t depth3 = static_cast<uint32_t>(depth % 3);
        const uint32_t next = static_cast<uint32_t>((depth + 1) % 3);
        if (depth == 9) backsearch = true;  // backward search is faster for depth >= 9

        const uint64_t added = parallel_chunks(N_FLIPSLICE_CLASS, 64, [&](uint32_t cb, uint32_t ce) {
            uint64_t cnt = 0;
            for (uint32_t fs_class = cb; fs_class < ce; ++fs_class) {
                const uint32_t flipslice = t.flipslice_rep[fs_class];
                const uint32_t flip = flipslice % N_FLIP;
                const uint32_t slice = flipslice >> 11;
                const uint64_t base = uint64_t{N_TWIST} * fs_class;
                for (uint32_t twist = 0; twist < N_TWIST; ++twist) {
                    const uint64_t idx = base + twist;
                    if (!backsearch && (idx & 15) == 0 && twist < N_TWIST - 16 &&
                        atomic_word(tab, idx) == 0xFFFFFFFFu) {
                        twist += 15;  // whole word unfilled: nothing to expand
                        continue;
                    }
                    const uint32_t v = atomic_get(tab, idx);
                    if (backsearch ? v != 3 : v != depth3) continue;

                    for (int m = 0; m < N_MOVE; ++m) {
                        uint32_t twist1 = t.twist_move[N_MOVE * twist + m];
                        const uint32_t flip1 = t.flip_move[N_MOVE * flip + m];
                        const uint32_t slice1 = t.slice_sorted_move[432 * slice + m] / N_PERM_4;
                        const uint32_t fs1 = (slice1 << 11) + flip1;
                        const uint32_t c1 = t.flipslice_classidx[fs1];
                        const uint32_t s1 = t.flipslice_sym[fs1];
                        twist1 = t.twist_conj[(twist1 << 4) + s1];
                        const uint64_t idx1 = uint64_t{N_TWIST} * c1 + twist1;
                        if (!backsearch) {
                            if (atomic_get(tab, idx1) == 3 && atomic_set_from3(tab, idx1, next)) {
                                ++cnt;
                                // A self-symmetric class has several twist representatives of
                                // the same position: fill them all.
                                uint32_t sym = fs_sym[c1];
                                if (sym != 1) {
                                    for (int k = 1; k < 16; ++k) {
                                        sym >>= 1;
                                        if (sym & 1) {
                                            const uint64_t idx2 =
                                                uint64_t{N_TWIST} * c1 + t.twist_conj[(twist1 << 4) + k];
                                            if (atomic_get(tab, idx2) == 3 && atomic_set_from3(tab, idx2, next))
                                                ++cnt;
                                        }
                                    }
                                }
                            }
                        } else if (atomic_get(tab, idx1) == depth3) {
                            if (atomic_set_from3(tab, idx, next)) ++cnt;
                            break;
                        }
                    }
                }
            }
            return cnt;
        });
        if (added == 0) throw std::logic_error("phase1_prun generation stalled");
        done += added;
        ++depth;
        log("  phase1_prun depth ", depth, ": ", done, "/", N_PHASE1_PRUN_ENTRIES);
    }
}

// Phase-2 pruning table (filled only up to depth 10; 3 means distance >= 11)
void build_phase2_prun(Tables& t, const Logger& log) {
    const std::vector<uint16_t> c_sym = build_c_sym(t);
    t.phase2_prun.assign(N_PHASE2_PRUN_WORDS, 0xFFFFFFFFu);
    uint32_t* tab = t.phase2_prun.data();

    prun_set(tab, 0, 0);
    uint64_t done = 1;
    int depth = 0;
    log("  phase2_prun depth 0: ", done, "/", N_PHASE2_PRUN_ENTRIES);

    while (depth < 10) {
        const uint32_t depth3 = static_cast<uint32_t>(depth % 3);
        const uint32_t next = static_cast<uint32_t>((depth + 1) % 3);

        const uint64_t added = parallel_chunks(N_CORNERS_CLASS, 4, [&](uint32_t cb, uint32_t ce) {
            uint64_t cnt = 0;
            for (uint32_t c_class = cb; c_class < ce; ++c_class) {
                const uint32_t corner = t.corner_rep[c_class];
                const uint64_t base = uint64_t{N_UD_EDGES} * c_class;
                for (uint32_t ud_edge = 0; ud_edge < N_UD_EDGES; ++ud_edge) {
                    const uint64_t idx = base + ud_edge;
                    if ((idx & 15) == 0 && ud_edge < N_UD_EDGES - 16 && atomic_word(tab, idx) == 0xFFFFFFFFu) {
                        ud_edge += 15;
                        continue;
                    }
                    if (atomic_get(tab, idx) != depth3) continue;

                    for (const uint8_t m : kPhase2Moves) {
                        uint32_t ud_edge1 = t.ud_edges_move[N_MOVE * ud_edge + m];
                        const uint32_t corner1 = t.corners_move[N_MOVE * corner + m];
                        const uint32_t c1 = t.corner_classidx[corner1];
                        const uint32_t s1 = t.corner_sym[corner1];
                        ud_edge1 = t.ud_edges_conj[(ud_edge1 << 4) + s1];
                        const uint64_t idx1 = uint64_t{N_UD_EDGES} * c1 + ud_edge1;
                        if (atomic_get(tab, idx1) == 3 && atomic_set_from3(tab, idx1, next)) {
                            ++cnt;
                            uint32_t sym = c_sym[c1];
                            if (sym != 1) {
                                for (int k = 1; k < 16; ++k) {
                                    sym >>= 1;
                                    if (sym & 1) {
                                        const uint64_t idx2 =
                                            uint64_t{N_UD_EDGES} * c1 + t.ud_edges_conj[(ud_edge1 << 4) + k];
                                        if (atomic_get(tab, idx2) == 3 && atomic_set_from3(tab, idx2, next)) ++cnt;
                                    }
                                }
                            }
                        }
                    }
                }
            }
            return cnt;
        });
        done += added;
        ++depth;
        log("  phase2_prun depth ", depth, ": ", done, "/", N_PHASE2_PRUN_ENTRIES);
    }
}

// Exact phase-2 distance table for (corners, slice permutation).
std::vector<int8_t> build_cornslice_depth(const Tables& t) {
    const size_t n = static_cast<size_t>(N_CORNERS) * N_PERM_4;
    std::vector<int8_t> d(n, -1);
    d[0] = 0;
    size_t done = 1;
    int depth = 0;
    while (done < n) {
        size_t added = 0;
        for (int corners = 0; corners < N_CORNERS; ++corners) {
            for (int slice = 0; slice < N_PERM_4; ++slice) {
                if (d[static_cast<size_t>(N_PERM_4) * corners + slice] != depth) continue;
                for (const uint8_t m : kPhase2Moves) {
                    const int corners1 = t.corners_move[N_MOVE * corners + m];
                    const int slice1 = t.slice_sorted_move[N_MOVE * slice + m];
                    const size_t idx1 = static_cast<size_t>(N_PERM_4) * corners1 + slice1;
                    if (d[idx1] == -1) {
                        d[idx1] = static_cast<int8_t>(depth + 1);
                        ++added;
                    }
                }
            }
        }
        if (added == 0) throw std::logic_error("cornslice_depth generation stalled");
        done += added;
        ++depth;
    }
    return d;
}

// Table that merges the U and D edge coordinates into the phase-2 UD-edge coordinate.
std::vector<uint16_t> build_edgemerge() {
    std::vector<uint16_t> t(static_cast<size_t>(N_U_EDGES_PHASE2) * N_PERM_4, 0);
    CubieCube c_u, c_d, c_ud;
    auto merge = [&]() {
        for (int e = 0; e < 8; ++e) {
            c_ud.ep[e] = -1;
            if (c_u.ep[e] >= UR && c_u.ep[e] <= UB) c_ud.ep[e] = c_u.ep[e];
            if (c_d.ep[e] >= DR && c_d.ep[e] <= DB) c_ud.ep[e] = c_d.ep[e];
            if (c_ud.ep[e] == -1) return false;
        }
        return true;
    };
    for (int i = 0; i < N_U_EDGES_PHASE2; ++i) {
        c_u.set_u_edges(i);
        for (int j = 0; j < N_CHOOSE_8_4; ++j) {
            c_d.set_d_edges(N_PERM_4 * j);
            if (!merge()) continue;
            for (int k = 0; k < N_PERM_4; ++k) {
                c_d.set_d_edges(N_PERM_4 * j + k);
                merge();
                t[static_cast<size_t>(N_PERM_4) * i + k] = static_cast<uint16_t>(c_ud.get_ud_edges());
            }
        }
    }
    return t;
}

// ---------------------------------------------------------------------------------------------
// Persistence

template <class T>
bool load_file(const fs::path& p, std::vector<T>& v, size_t n) {
    std::error_code ec;
    const auto size = fs::file_size(p, ec);
    if (ec || size != n * sizeof(T)) return false;
    std::ifstream in(p, std::ios::binary);
    v.resize(n);
    in.read(reinterpret_cast<char*>(v.data()), static_cast<std::streamsize>(n * sizeof(T)));
    return static_cast<bool>(in);
}

template <class T>
bool save_file(const fs::path& p, const std::vector<T>& v) {
    fs::path tmp = p;
    tmp += ".tmp";
    {
        std::ofstream out(tmp, std::ios::binary | std::ios::trunc);
        out.write(reinterpret_cast<const char*>(v.data()), static_cast<std::streamsize>(v.size() * sizeof(T)));
        if (!out) return false;
    }
    std::error_code ec;
    fs::rename(tmp, p, ec);
    return !ec;
}

// Persistence context: dir == nullptr means "in memory only".
struct Store {
    const fs::path* dir;
    const Logger& log;

    template <class T>
    bool try_load(const char* name, std::vector<T>& v, size_t n) const {
        if (!dir) return false;
        if (load_file(*dir / name, v, n)) return true;
        v.clear();
        return false;
    }
    template <class T>
    void save(const char* name, const std::vector<T>& v) const {
        if (!dir) return;
        if (!save_file(*dir / name, v)) log("  warning: could not write ", (*dir / name).string());
    }
    // Load one file, or run `gen` and save its result.
    template <class T, class Gen>
    void table(const char* name, std::vector<T>& v, size_t n, Gen gen) const {
        if (try_load(name, v, n)) return;
        log("creating ", name, " table...");
        const auto t0 = std::chrono::steady_clock::now();
        v = gen();
        if (v.size() != n) throw std::logic_error(std::string("wrong size for table ") + name);
        save(name, v);
        const std::chrono::duration<double> dt = std::chrono::steady_clock::now() - t0;
        log("  ", name, " done in ", dt.count(), " s");
    }
};

std::shared_ptr<const Tables> build_all(const fs::path* dir, std::ostream* os) {
    const Logger log(os);
    if (dir) {
        std::error_code ec;
        fs::create_directories(*dir, ec);
    }
    const Store st{dir, log};
    auto tp = std::make_shared<Tables>();
    Tables& t = *tp;
    using CC = CubieCube;

    const size_t m = N_MOVE;
    st.table("move_twist", t.twist_move, N_TWIST * m,
             [] { return build_move_table(N_TWIST, true, &CC::set_twist, &CC::get_twist); });
    st.table("move_flip", t.flip_move, N_FLIP * m,
             [] { return build_move_table(N_FLIP, false, &CC::set_flip, &CC::get_flip); });
    st.table("move_slice_sorted", t.slice_sorted_move, N_SLICE_SORTED * m, [] {
        return build_move_table(N_SLICE_SORTED, false, &CC::set_slice_sorted, &CC::get_slice_sorted);
    });
    st.table("move_u_edges", t.u_edges_move, N_SLICE_SORTED * m,
             [] { return build_move_table(N_SLICE_SORTED, false, &CC::set_u_edges, &CC::get_u_edges); });
    st.table("move_d_edges", t.d_edges_move, N_SLICE_SORTED * m,
             [] { return build_move_table(N_SLICE_SORTED, false, &CC::set_d_edges, &CC::get_d_edges); });
    st.table("move_ud_edges", t.ud_edges_move, N_UD_EDGES * m, [] {
        return build_move_table(N_UD_EDGES, false, &CC::set_ud_edges, &CC::get_ud_edges, true);
    });
    st.table("move_corners", t.corners_move, N_CORNERS * m,
             [] { return build_move_table(N_CORNERS, true, &CC::set_corners, &CC::get_corners); });

    st.table("conj_twist", t.twist_conj, size_t{N_TWIST} * N_SYM_D4h, build_twist_conj);
    st.table("conj_ud_edges", t.ud_edges_conj, size_t{N_UD_EDGES} * N_SYM_D4h, build_ud_edges_conj);

    // The three flip-slice files (and the three corner files) are generated together.
    const size_t n_fs = size_t{N_FLIP} * N_SLICE;
    if (!(st.try_load("fs_classidx", t.flipslice_classidx, n_fs) && st.try_load("fs_sym", t.flipslice_sym, n_fs) &&
          st.try_load("fs_rep", t.flipslice_rep, N_FLIPSLICE_CLASS))) {
        log("creating flipslice sym-tables...");
        build_flipslice_classes(t);
        st.save("fs_classidx", t.flipslice_classidx);
        st.save("fs_sym", t.flipslice_sym);
        st.save("fs_rep", t.flipslice_rep);
    }
    if (!(st.try_load("co_classidx", t.corner_classidx, N_CORNERS) && st.try_load("co_sym", t.corner_sym, N_CORNERS) &&
          st.try_load("co_rep", t.corner_rep, N_CORNERS_CLASS))) {
        log("creating corner sym-tables...");
        build_corner_classes(t);
        st.save("co_classidx", t.corner_classidx);
        st.save("co_sym", t.corner_sym);
        st.save("co_rep", t.corner_rep);
    }

    st.table("phase1_prun", t.phase1_prun, N_PHASE1_PRUN_WORDS, [&] {
        build_phase1_prun(t, log);
        return std::move(t.phase1_prun);
    });
    st.table("phase2_prun", t.phase2_prun, N_PHASE2_PRUN_WORDS, [&] {
        build_phase2_prun(t, log);
        return std::move(t.phase2_prun);
    });
    st.table("phase2_cornsliceprun", t.cornslice_depth, size_t{N_CORNERS} * N_PERM_4,
             [&] { return build_cornslice_depth(t); });
    st.table("phase2_edgemerge", t.edgemerge, size_t{N_U_EDGES_PHASE2} * N_PERM_4, build_edgemerge);
    return tp;
}

}  // namespace

std::shared_ptr<const Tables> Tables::load_or_generate(const fs::path& dir, std::ostream* log) {
    return build_all(&dir, log);
}

std::shared_ptr<const Tables> Tables::generate(std::ostream* log) { return build_all(nullptr, log); }

uint32_t Tables::phase1_depth3(int flip, int slice, int twist) const {
    const uint32_t fs = static_cast<uint32_t>(N_FLIP * slice + flip);
    const uint64_t idx = uint64_t{N_TWIST} * flipslice_classidx[fs] +
                         twist_conj[(static_cast<uint32_t>(twist) << 4) + flipslice_sym[fs]];
    return prun_get(phase1_prun.data(), idx);
}

uint32_t Tables::phase2_depth3(int corners, int ud_edges) const {
    const uint64_t idx = uint64_t{N_UD_EDGES} * corner_classidx[corners] +
                         ud_edges_conj[(static_cast<uint32_t>(ud_edges) << 4) + corner_sym[corners]];
    return prun_get(phase2_prun.data(), idx);
}

int Tables::get_depth_phase1(int flip, int slice, int twist) const {
    uint32_t depth_mod3 = phase1_depth3(flip, slice, twist);
    int depth = 0;
    while (flip != 0 || slice != 0 || twist != 0) {
        if (depth_mod3 == 0) depth_mod3 = 3;
        bool stepped = false;
        for (int m = 0; m < N_MOVE; ++m) {
            const int twist1 = twist_move[N_MOVE * twist + m];
            const int flip1 = flip_move[N_MOVE * flip + m];
            const int slice1 = slice_sorted_move[N_MOVE * slice * N_PERM_4 + m] / N_PERM_4;
            if (phase1_depth3(flip1, slice1, twist1) == depth_mod3 - 1) {
                ++depth;
                twist = twist1;
                flip = flip1;
                slice = slice1;
                --depth_mod3;
                stepped = true;
                break;
            }
        }
        if (!stepped) throw std::logic_error("inconsistent phase1_prun table");
    }
    return depth;
}

int Tables::get_depth_phase2(int corners, int ud_edges) const {
    uint32_t depth_mod3 = phase2_depth3(corners, ud_edges);
    if (depth_mod3 == 3) return 11;  // unfilled entry: depth >= 11
    int depth = 0;
    while (corners != 0 || ud_edges != 0) {
        if (depth_mod3 == 0) depth_mod3 = 3;
        bool stepped = false;
        for (const uint8_t m : kPhase2Moves) {
            const int corners1 = corners_move[N_MOVE * corners + m];
            const int ud_edges1 = ud_edges_move[N_MOVE * ud_edges + m];
            if (phase2_depth3(corners1, ud_edges1) == depth_mod3 - 1) {
                ++depth;
                corners = corners1;
                ud_edges = ud_edges1;
                --depth_mod3;
                stepped = true;
                break;
            }
        }
        if (!stepped) throw std::logic_error("inconsistent phase2_prun table");
    }
    return depth;
}

}  // namespace twophase
