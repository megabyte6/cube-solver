#include "twophase/solver.hpp"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdlib>
#include <iostream>
#include <mutex>
#include <sstream>
#include <stdexcept>
#include <thread>

#include "twophase/cubiecube.hpp"
#include "twophase/facecube.hpp"
#include "twophase/symmetry.hpp"

namespace twophase {

namespace {

using Clock = std::chrono::steady_clock;

// Exact child distance from the parent's exact distance i and the child's value mod 3 j.
constexpr std::array<int8_t, 60> kDistance = [] {
    std::array<int8_t, 60> d{};
    for (int i = 0; i < 20; ++i) {
        for (int j = 0; j < 3; ++j) {
            int v = (i / 3) * 3 + j;
            if (i % 3 == 2 && j == 0)
                v += 3;
            else if (i % 3 == 0 && j == 2)
                v -= 3;
            d[3 * i + j] = static_cast<int8_t>(v);
        }
    }
    return d;
}();

struct SharedSearchState {
    std::atomic<bool> terminated{false};
    std::atomic<int> shortest_length{999};
    std::atomic<bool> have_solution{false};
    std::mutex mtx;
    std::vector<int> best_solution;  // guarded by mtx

    Clock::time_point start_time;
    Clock::duration timeout{};
    int max_length = 20;
};

class SearchWorker {
   public:
    SearchWorker(const Tables& t, SharedSearchState& shared, const CubieCube& cube, int rot, int inv)
        : t_(t), sh_(shared), cube_(cube), rot_(rot), inv_(inv) {}

    // Set up this thread's (rotated / inverted) cube and run IDA* phase 1.
    void run() {
        const SymmetryData& sy = symmetry();
        CubieCube c;
        if (rot_ == 0) {
            c = cube_;
        } else if (rot_ == 1) {
            c = sy.sym_cube[32];
            c.multiply(cube_);
            c.multiply(sy.sym_cube[16]);
        } else {
            c = sy.sym_cube[16];
            c.multiply(cube_);
            c.multiply(sy.sym_cube[32]);
        }
        if (inv_ == 1) c = c.inverse();

        twist_ = c.get_twist();
        flip_ = c.get_flip();
        slice_sorted_ = c.get_slice_sorted();
        u_edges_ = c.get_u_edges();
        d_edges_ = c.get_d_edges();
        corners_ = c.get_corners();

        const int dist = t_.get_depth_phase1(flip_, slice_sorted_ / N_PERM_4, twist_);
        for (int togo1 = dist; togo1 < 20; ++togo1) {
            n1_ = 0;
            search(flip_, twist_, slice_sorted_, dist, togo1);
        }
    }

   private:
    // Phase 1 IDA*: reach G1 (twist, flip and slice all zero).
    void search(int flip, int twist, int slice_sorted, int dist, int togo1) {
        if (sh_.terminated.load(std::memory_order_relaxed)) return;
        if (togo1 == 0) {
            phase1_leaf(slice_sorted);
            return;
        }
        for (int m = 0; m < N_MOVE; ++m) {
            // Already in H with few moves left: such sequences are produced by phase 2 instead.
            if (dist == 0 && togo1 < 5 && is_phase2_move(m)) continue;
            if (n1_ > 0) {
                const int diff = move_face(sofar1_[n1_ - 1]) - move_face(m);
                if (diff == 0 || diff == 3) continue;
            }
            const int flip1 = t_.flip_move[N_MOVE * flip + m];
            const int twist1 = t_.twist_move[N_MOVE * twist + m];
            const int ss1 = t_.slice_sorted_move[N_MOVE * slice_sorted + m];
            const int dist1 = kDistance[3 * dist + t_.phase1_depth3(flip1, ss1 / N_PERM_4, twist1)];
            if (dist1 >= togo1) continue;
            sofar1_[n1_++] = static_cast<uint8_t>(m);
            search(flip1, twist1, ss1, dist1, togo1 - 1);
            --n1_;
        }
    }

    // A phase-1 solution: set up phase 2 from the corresponding cube.
    void phase1_leaf(int slice_sorted) {
        if (sh_.have_solution.load(std::memory_order_relaxed) && Clock::now() > sh_.start_time + sh_.timeout)
            sh_.terminated.store(true, std::memory_order_relaxed);

        const int m = n1_ > 0 ? int{sofar1_[n1_ - 1]} : int{U1};
        int corners;
        if (m == R3 || m == F3 || m == L3 || m == B3) {
            // The R1/F1/L1/B1 sibling leaf was visited just before; apply R2/F2/L2/B2 to it.
            corners = t_.corners_move[N_MOVE * cornersave_ + m - 1];
        } else {
            corners = corners_;
            for (int i = 0; i < n1_; ++i) corners = t_.corners_move[N_MOVE * corners + sofar1_[i]];
            cornersave_ = corners;
        }

        // Phase 2 uses at most 10 moves, and the total must beat the best solution so far.
        const int togo2_limit = std::min(sh_.shortest_length.load(std::memory_order_relaxed) - n1_, 11);
        if (t_.cornslice_depth[N_PERM_4 * corners + slice_sorted] >= togo2_limit) return;

        int u = u_edges_, d = d_edges_;
        for (int i = 0; i < n1_; ++i) {
            u = t_.u_edges_move[N_MOVE * u + sofar1_[i]];
            d = t_.d_edges_move[N_MOVE * d + sofar1_[i]];
        }
        const int ud_edges = t_.edgemerge[N_PERM_4 * u + d % N_PERM_4];

        const int dist2 = t_.get_depth_phase2(corners, ud_edges);
        for (int togo2 = dist2; togo2 < togo2_limit; ++togo2) {
            n2_ = 0;
            phase2_done_ = false;
            search_phase2(corners, ud_edges, slice_sorted, dist2, togo2);
            if (phase2_done_) break;
        }
    }

    // Phase 2 IDA*: solve within G1 = <U, D, R2, L2, F2, B2>.
    void search_phase2(int corners, int ud_edges, int slice_sorted, int dist, int togo2) {
        if (sh_.terminated.load(std::memory_order_relaxed) || phase2_done_) return;
        if (togo2 == 0 && slice_sorted == 0) {
            record_solution();
            phase2_done_ = true;
            return;
        }
        const int prev = n2_ > 0 ? sofar2_[n2_ - 1] : (n1_ > 0 ? sofar1_[n1_ - 1] : -1);
        for (const uint8_t m : kPhase2Moves) {
            if (prev >= 0) {
                const int diff = move_face(prev) - move_face(m);
                if (diff == 0 || diff == 3) continue;
            }
            const int c1 = t_.corners_move[N_MOVE * corners + m];
            const int e1 = t_.ud_edges_move[N_MOVE * ud_edges + m];
            const int s1 = t_.slice_sorted_move[N_MOVE * slice_sorted + m];
            const uint32_t d3 = t_.phase2_depth3(c1, e1);
            if (d3 == 3) continue;  // distance >= 11 > any togo2
            const int dist1 = kDistance[3 * dist + d3];
            if (std::max<int>(dist1, t_.cornslice_depth[N_PERM_4 * c1 + s1]) >= togo2) continue;
            sofar2_[n2_++] = m;
            search_phase2(c1, e1, s1, dist1, togo2 - 1);
            --n2_;
        }
    }

    // Keep the shortest full solution found so far.
    void record_solution() {
        std::lock_guard<std::mutex> lock(sh_.mtx);
        const int len = n1_ + n2_;
        if (!sh_.have_solution.load(std::memory_order_relaxed) || static_cast<int>(sh_.best_solution.size()) > len) {
            std::vector<int> man(sofar1_.begin(), sofar1_.begin() + n1_);
            man.insert(man.end(), sofar2_.begin(), sofar2_.begin() + n2_);
            if (inv_ == 1) {  // we solved the inverse cube
                std::reverse(man.begin(), man.end());
                for (int& mv : man) mv = inverse_move(mv);
            }
            const SymmetryData& sy = symmetry();
            for (int& mv : man) mv = sy.conj_move[N_MOVE * 16 * rot_ + mv];
            sh_.best_solution = std::move(man);
            sh_.have_solution.store(true, std::memory_order_relaxed);
            sh_.shortest_length.store(len, std::memory_order_relaxed);
        }
        if (sh_.shortest_length.load(std::memory_order_relaxed) <= sh_.max_length)
            sh_.terminated.store(true, std::memory_order_relaxed);
    }

    const Tables& t_;
    SharedSearchState& sh_;
    const CubieCube cube_;
    const int rot_, inv_;

    // Coordinates of the rotated/inverted start cube.
    int twist_ = 0, flip_ = 0, slice_sorted_ = 0, u_edges_ = 0, d_edges_ = 0, corners_ = 0;

    std::array<uint8_t, 32> sofar1_{};
    std::array<uint8_t, 32> sofar2_{};
    int n1_ = 0, n2_ = 0;
    bool phase2_done_ = false;
    int cornersave_ = 0;
};

std::string run_search(const Tables& tables, const CubieCube& cc, int max_length, double timeout_s) {
    SharedSearchState shared;
    shared.start_time = Clock::now();
    shared.timeout = std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(timeout_s));
    shared.max_length = max_length;

    const std::vector<int> syms = cc.symmetries();
    const bool rot_sym =
        std::any_of(syms.begin(), syms.end(), [](int s) { return s == 16 || s == 20 || s == 24 || s == 28; });
    const bool anti_sym = std::any_of(syms.begin(), syms.end(), [](int s) { return s >= N_SYM; });

    std::vector<int> tr;
    if (rot_sym)
        tr = {0, 3};  // 3-fold diagonal symmetry: search one direction and the inverse
    else
        tr = {0, 1, 2, 3, 4, 5};
    if (anti_sym) tr.erase(std::remove_if(tr.begin(), tr.end(), [](int i) { return i >= 3; }), tr.end());

    std::vector<SearchWorker> workers;
    workers.reserve(tr.size());
    for (int i : tr) workers.emplace_back(tables, shared, cc, i % 3, i / 3);
    std::vector<std::thread> threads;
    threads.reserve(workers.size());
    for (auto& w : workers) threads.emplace_back([&w] { w.run(); });
    for (auto& th : threads) th.join();

    std::string s;
    for (int m : shared.best_solution) s += move_name(m) + ' ';
    return s + "(" + std::to_string(shared.best_solution.size()) + "f)";
}

// Facelet string -> verified cubie cube. Returns the error message on failure.
std::optional<std::string> parse_cube(const std::string& s, CubieCube& out) {
    FaceCube fc;
    if (auto err = fc.from_string(s)) return err;
    out = fc.to_cubie_cube();
    return out.verify();
}

}  // namespace

Solver::Solver(std::shared_ptr<const Tables> tables) : tables_(std::move(tables)) {
    if (!tables_) throw std::invalid_argument("Solver: null tables");
}

std::string Solver::solve(const std::string& cube, int max_length, double timeout_s) const {
    CubieCube cc;
    if (auto err = parse_cube(cube, cc)) return *err;
    return run_search(*tables_, cc, max_length, timeout_s);
}

std::string Solver::solveto(const std::string& cube, const std::string& goal, int max_length,
                            double timeout_s) const {
    FaceCube fc0, fcg;
    if (auto err = fc0.from_string(cube)) return "first cube " + *err;
    if (auto err = fcg.from_string(goal)) return "second cube " + *err;
    const CubieCube cc0 = fc0.to_cubie_cube();
    if (auto err = cc0.verify()) return "first cube " + *err;
    const CubieCube ccg = fcg.to_cubie_cube();
    if (auto err = ccg.verify()) return "second cube " + *err;
    // cc0 * S = ccg  <=>  (ccg^-1 * cc0) * S = Id
    CubieCube cc = ccg.inverse();
    cc.multiply(cc0);
    return run_search(*tables_, cc, max_length, timeout_s);
}

// ---------------------------------------------------------------------------------------------
// Free-function API backed by a process-wide default solver.

namespace {
std::mutex g_mutex;
std::shared_ptr<const Solver> g_solver;

std::shared_ptr<const Solver> default_solver() {
    std::lock_guard<std::mutex> lock(g_mutex);
    if (!g_solver) g_solver = std::make_shared<Solver>(Tables::load_or_generate(default_table_dir(), &std::cerr));
    return g_solver;
}
}  // namespace

std::string default_table_dir() {
    const char* env = std::getenv("TWOPHASE_TABLE_DIR");
    return (env && *env) ? env : "twophase";
}

void init(const std::string& table_dir) {
    auto solver = std::make_shared<Solver>(Tables::load_or_generate(table_dir, &std::cerr));
    std::lock_guard<std::mutex> lock(g_mutex);
    g_solver = std::move(solver);
}

std::string solve(const std::string& cube, int max_length, double timeout_s) {
    return default_solver()->solve(cube, max_length, timeout_s);
}

std::string solveto(const std::string& cube, const std::string& goal, int max_length, double timeout_s) {
    return default_solver()->solveto(cube, goal, max_length, timeout_s);
}

std::string random_cube() {
    thread_local std::mt19937_64 rng{std::random_device{}()};
    CubieCube cc;
    cc.randomize(rng);
    return cc.to_facelet_cube().to_string();
}

std::vector<int> parse_moves(const std::string& solution) {
    std::vector<int> moves;
    std::istringstream in(solution);
    std::string tok;
    while (in >> tok) {
        if (tok.front() == '(') break;  // "(Nf)" length suffix
        static const std::string faces = "URFDLB";
        const auto face = faces.find(tok[0]);
        if (face == std::string::npos || tok.size() > 2) throw std::invalid_argument("bad move: " + tok);
        int power = 0;
        if (tok.size() == 2) {
            switch (tok[1]) {
                case '1': power = 0; break;
                case '2': power = 1; break;
                case '3':
                case '\'': power = 2; break;
                default: throw std::invalid_argument("bad move: " + tok);
            }
        }
        moves.push_back(3 * static_cast<int>(face) + power);
    }
    return moves;
}

}  // namespace twophase
