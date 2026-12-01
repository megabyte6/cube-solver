// Robot executor: speaks the line protocol described in README.md on stdin/stdout.
//
//   cube_solver [--dry-run] [--tables DIR] [--max-length N] [--solve-timeout S]
//               [--move-delay MS] [--fault-after N] [--substitute "R'=R' R' R" ...]
//
// stdout carries protocol replies only. At startup the real stdout is duplicated to a private
// descriptor and fd 1 is pointed at stderr, so stray prints from anywhere end up on stderr.

#include <poll.h>
#include <signal.h>
#include <unistd.h>

#include <atomic>
#include <cerrno>
#include <chrono>
#include <condition_variable>
#include <cstdlib>
#include <deque>
#include <filesystem>
#include <iostream>
#include <mutex>
#include <optional>
#include <string>
#include <thread>

#include "hal/motors.hpp"
#include "protocol.hpp"
#include "twophase/solver.hpp"
#include "twophase/tables.hpp"

namespace {

// Raised by signals or when the controller goes away; motor loops poll it.
std::atomic<bool> g_abort{false};

extern "C" void on_signal(int) { g_abort.store(true); }

int g_reply_fd = -1;

// Write one reply line to the protocol channel. Returns false if the peer is gone.
bool send_line(const std::string& line) {
    const std::string s = line + "\n";
    size_t off = 0;
    while (off < s.size()) {
        const ssize_t n = ::write(g_reply_fd, s.data() + off, s.size() - off);
        if (n < 0 && errno == EINTR) continue;
        if (n <= 0) return false;
        off += static_cast<size_t>(n);
    }
    return true;
}

// True if the reading end of our reply pipe has been closed (the controller died).
bool reply_channel_broken() {
    pollfd p{g_reply_fd, 0, 0};
    return ::poll(&p, 1, 0) > 0 && (p.revents & (POLLERR | POLLHUP | POLLNVAL));
}

// Reads stdin on a background thread so the main thread can notice aborts while idle.
class LineReader {
   public:
    LineReader() {
        std::thread([this] { loop(); }).detach();
    }

    // Next line, or nullopt on EOF or abort.
    std::optional<std::string> next() {
        std::unique_lock<std::mutex> lock(mtx_);
        for (;;) {
            if (!lines_.empty()) {
                std::string l = std::move(lines_.front());
                lines_.pop_front();
                return l;
            }
            if (eof_ || g_abort.load()) return std::nullopt;
            cv_.wait_for(lock, std::chrono::milliseconds(50));
        }
    }

   private:
    void loop() {
        std::string partial;
        char buf[4096];
        for (;;) {
            const ssize_t n = ::read(STDIN_FILENO, buf, sizeof buf);
            if (n < 0 && errno == EINTR) continue;
            if (n <= 0) break;
            for (ssize_t i = 0; i < n; ++i) {
                if (buf[i] == '\n') {
                    push(std::move(partial));
                    partial.clear();
                } else if (partial.size() <= robot::kMaxLineLength) {  // longer lines are rejected anyway
                    partial += buf[i];
                }
            }
        }
        std::lock_guard<std::mutex> lock(mtx_);
        if (!partial.empty()) lines_.push_back(std::move(partial));  // last line without '\n'
        eof_ = true;
        cv_.notify_all();
    }

    void push(std::string line) {
        std::lock_guard<std::mutex> lock(mtx_);
        lines_.push_back(std::move(line));
        cv_.notify_all();
    }

    std::mutex mtx_;
    std::condition_variable cv_;
    std::deque<std::string> lines_;
    bool eof_ = false;
};

std::string default_table_dir() {
    if (const char* env = std::getenv("TWOPHASE_TABLE_DIR"); env && *env) return env;
    // Next to the executable, so it does not depend on the controller's working directory.
    std::error_code ec;
    const auto exe = std::filesystem::read_symlink("/proc/self/exe", ec);
    return ec ? "twophase" : (exe.parent_path() / "twophase").string();
}

void usage(const char* argv0) {
    std::cerr << "usage: " << argv0
              << " [--dry-run] [--tables DIR] [--max-length N] [--solve-timeout S]\n"
                 "       [--move-delay MS] [--fault-after N] [--substitute MOVE=MOVES ...]\n\n"
                 "Reads protocol commands (PING, MOVE, SOLVE, QUIT) on stdin, one reply per line on stdout.\n"
                 "  --dry-run         no motors; log moves to stderr\n"
                 "  --tables DIR      solver tables (default: $TWOPHASE_TABLE_DIR or <exe dir>/twophase)\n"
                 "  --max-length N    accept the first solution with <= N moves (default 20)\n"
                 "  --solve-timeout S solver time budget in seconds (default 3)\n"
                 "  --move-delay MS   dry run: simulated time per turn (default 0)\n"
                 "  --fault-after N   dry run: simulate a MOTOR_FAULT on the N-th turn\n"
                 "  --substitute S    run other turns in place of one, e.g. \"R'=R' R' R\" (repeatable;\n"
                 "                    the replacement must have the same effect on the cube)\n";
}

}  // namespace

int main(int argc, char** argv) {
    // Claim stdout for the protocol and send everything else that writes to fd 1 to stderr.
    g_reply_fd = ::dup(STDOUT_FILENO);
    if (g_reply_fd < 0 || ::dup2(STDERR_FILENO, STDOUT_FILENO) < 0) {
        std::perror("dup");
        return 1;
    }

    ::signal(SIGPIPE, SIG_IGN);  // a dead controller must not kill us before the motors are parked
    struct sigaction sa{};
    sa.sa_handler = on_signal;
    sigemptyset(&sa.sa_mask);
    ::sigaction(SIGINT, &sa, nullptr);
    ::sigaction(SIGTERM, &sa, nullptr);
    ::sigaction(SIGHUP, &sa, nullptr);

    bool dry_run = false;
    std::string table_dir = default_table_dir();
    robot::SolveOptions solve_opts;
    int move_delay_ms = 0, fault_after = 0;
    robot::Substitutions substitutions;
    try {
        for (int i = 1; i < argc; ++i) {
            const std::string a = argv[i];
            auto value = [&]() -> std::string {
                if (i + 1 >= argc) throw std::invalid_argument("missing value for " + a);
                return argv[++i];
            };
            if (a == "--dry-run")
                dry_run = true;
            else if (a == "--tables")
                table_dir = value();
            else if (a == "--max-length")
                solve_opts.max_length = std::stoi(value());
            else if (a == "--solve-timeout")
                solve_opts.timeout_s = std::stod(value());
            else if (a == "--move-delay")
                move_delay_ms = std::stoi(value());
            else if (a == "--fault-after")
                fault_after = std::stoi(value());
            else if (a == "--substitute")
                robot::add_substitution(substitutions, value());
            else if (a == "-h" || a == "--help") {
                usage(argv[0]);
                return 0;
            } else
                throw std::invalid_argument("unknown option " + a);
        }
    } catch (const std::exception& e) {
        std::cerr << "error: " << e.what() << "\n";
        usage(argv[0]);
        return 2;
    }

    // Startup: motors first, then solver tables, then READY.
    std::unique_ptr<hal::MotorController> motors;
    std::shared_ptr<const twophase::Tables> tables;
    try {
        motors = dry_run ? hal::make_dry_run_motors(std::chrono::milliseconds(move_delay_ms), fault_after, &g_abort)
                         : hal::make_gpio_motors(&g_abort);
        std::cerr << "loading solver tables from " << table_dir << std::endl;
        tables = twophase::Tables::load_or_generate(table_dir, &std::cerr);
    } catch (const std::exception& e) {
        std::cerr << "startup failed: " << e.what() << std::endl;
        if (motors) motors->park();
        return 1;
    }
    const twophase::Solver solver(tables);
    for (const auto& [from, to] : substitutions) {
        std::cerr << "substituting " << from << " ->";
        for (const auto& t : to) std::cerr << " " << robot::format_move(t);
        std::cerr << std::endl;
    }
    robot::CommandProcessor processor(*motors, solver, solve_opts, std::move(substitutions));

    // Watch for the controller disappearing while we are busy moving.
    std::thread([] {
        while (!g_abort.load()) {
            if (reply_channel_broken()) {
                std::cerr << "controller went away" << std::endl;
                g_abort.store(true);
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
        }
    }).detach();

    LineReader reader;
    if (!send_line("READY")) {
        motors->park();
        return 1;
    }

    int exit_code = 0;
    while (auto line = reader.next()) {
        std::cerr << "> " << *line << std::endl;
        std::string reply;
        try {
            reply = processor.handle(*line);
        } catch (const hal::MotionAborted&) {
            std::cerr << "motion aborted, parking motors" << std::endl;
            exit_code = 1;
            break;
        }
        std::cerr << "< " << reply << std::endl;
        if (!send_line(reply)) {
            exit_code = 1;
            break;
        }
        if (processor.quit_requested()) break;
    }
    if (g_abort.load() && !processor.quit_requested()) exit_code = 1;

    // EOF, QUIT, signal or lost controller: stop the motors safely.
    motors->park();
    std::cerr << "exiting" << std::endl;
    std::_Exit(exit_code);  // background threads may be blocked in read(); don't wait for them
}
