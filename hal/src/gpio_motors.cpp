// Stepper motor backend using libgpiod v2. Originally the standalone
// cube_motor.cpp, which is now a bench-test CLI on top of this backend
// (hal/tools/cube_motor.cpp).

#include "hal/motors.hpp"

#ifdef HAL_HAVE_GPIOD

#include <dirent.h>
#include <gpiod.h>
#include <sched.h>
#include <time.h>

#include <algorithm>
#include <cctype>
#include <cerrno>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <string>
#include <thread>
#include <vector>

namespace hal {

namespace {

constexpr int FULL_STEPS_PER_REV = 200;
constexpr int MICROSTEPS = 8;
constexpr double GEAR_RATIO = 1.0;

constexpr int START_SPS = 400;
constexpr int MAX_SPS = 1500;
constexpr int ACCEL_STEPS = 100;

constexpr long STEPS_PER_QUARTER =
    static_cast<long>(FULL_STEPS_PER_REV * MICROSTEPS * GEAR_RATIO / 4.0 + 0.5);

// Slop in the motor-to-face coupling stops the face short of a full 90deg.
// Each turn goes OVERSHOOT_DEG past the target and then backs off by the same
// amount, so the net motor movement is still an exact multiple of 90deg (no
// drift) but the extra push seats the face on its detent. 0 disables it.
constexpr double OVERSHOOT_DEG = 7.0;
constexpr long OVERSHOOT_STEPS = static_cast<long>(
    FULL_STEPS_PER_REV * MICROSTEPS * GEAR_RATIO * OVERSHOOT_DEG / 360.0 + 0.5);
constexpr auto SETTLE_TIME =
    std::chrono::milliseconds(150); // pause after each turn

// Flip every motor's DIR signal. Set this when all faces turn the wrong way
// (e.g. the motors or their wiring are reversed); "clockwise" always means
// clockwise looking at the face, whatever level that needs on the DIR pin.
constexpr bool INVERT_DIR = true;

constexpr auto ENABLE_DELAY =
    std::chrono::milliseconds(2); // driver wake-up after EN goes low

struct MotorPins {
  char face;
  const char *step;
  const char *dir;
  const char *en; // this motor's driver enable, active low
};
const MotorPins PINS[] = {
    {'U', "GPIO17", "GPIO27", "GPIO22"}, {'D', "GPIO23", "GPIO24", "GPIO4"},
    {'F', "GPIO5", "GPIO6", "GPIO18"},   {'B', "GPIO13", "GPIO19", "GPIO25"},
    {'L', "GPIO26", "GPIO16", "GPIO12"}, {'R', "GPIO20", "GPIO21", "GPIO14"},
};

// Every /dev/gpiochipN, sorted by N.
std::vector<std::string> gpio_chip_paths() {
  std::vector<std::pair<int, std::string>> found;
  if (DIR *d = opendir("/dev")) {
    while (const dirent *e = readdir(d)) {
      const char *n = e->d_name;
      if (std::strncmp(n, "gpiochip", 8) != 0 || !std::isdigit(n[8]))
        continue;
      found.emplace_back(std::atoi(n + 8), std::string("/dev/") + n);
    }
    closedir(d);
  }
  std::sort(found.begin(), found.end());
  std::vector<std::string> paths;
  for (auto &f : found)
    paths.push_back(std::move(f.second));
  return paths;
}

class Pin {
public:
  Pin() = default;
  Pin(const Pin &) = delete;
  Pin &operator=(const Pin &) = delete;
  Pin(Pin &&o) noexcept : req_(o.req_), offset_(o.offset_) { o.req_ = nullptr; }
  ~Pin() {
    if (req_)
      gpiod_line_request_release(req_);
  }

  // `spec` is a line name ("GPIO17") or "<chip>:<offset>".
  static Pin open(const char *spec, int initial) {
    gpiod_chip *chip = nullptr;
    int off = -1;
    if (const char *colon = std::strchr(spec, ':')) {
      const std::string path =
          "/dev/gpiochip" + std::string(spec, colon - spec);
      chip = gpiod_chip_open(path.c_str());
      off = std::atoi(colon + 1);
      if (!chip)
        throw std::runtime_error("cannot open " + path + ": " +
                                 std::strerror(errno));
    } else {
      // Line names are spread across several chips (on the BeagleY-AI the
      // header pins live on gpiochip1, 2 and 3), so search all of them.
      std::string scanned, unopened;
      for (const std::string &path : gpio_chip_paths()) {
        gpiod_chip *c = gpiod_chip_open(path.c_str());
        if (!c) {
          unopened += " " + path + " (" + std::strerror(errno) + ")";
          continue;
        }
        scanned += " " + path;
        const int o = gpiod_chip_get_line_offset_from_name(c, spec);
        if (o >= 0) {
          chip = c;
          off = o;
          break;
        }
        gpiod_chip_close(c);
      }
      if (!chip) {
        std::string msg = std::string("cannot find GPIO '") + spec + "'";
        msg += scanned.empty() ? "; no chips scanned" : "; scanned:" + scanned;
        if (!unopened.empty())
          msg += "; could not open:" + unopened + " (run with sudo?)";
        throw std::runtime_error(
            msg + " (check names with: gpioinfo | grep -i gpio)");
      }
    }
    if (off < 0) {
      gpiod_chip_close(chip);
      throw std::runtime_error(std::string("bad GPIO offset in '") + spec +
                               "'");
    }

    gpiod_line_settings *s = gpiod_line_settings_new();
    gpiod_line_settings_set_direction(s, GPIOD_LINE_DIRECTION_OUTPUT);
    gpiod_line_settings_set_output_value(
        s, initial ? GPIOD_LINE_VALUE_ACTIVE : GPIOD_LINE_VALUE_INACTIVE);
    gpiod_line_config *lc = gpiod_line_config_new();
    const unsigned int offs[1] = {static_cast<unsigned int>(off)};
    gpiod_line_config_add_line_settings(lc, offs, 1, s);
    gpiod_request_config *rc = gpiod_request_config_new();
    gpiod_request_config_set_consumer(rc, "cube");

    Pin p;
    p.req_ = gpiod_chip_request_lines(chip, rc, lc);
    p.offset_ = static_cast<unsigned int>(off);
    gpiod_request_config_free(rc);
    gpiod_line_config_free(lc);
    const int req_errno = errno;
    gpiod_line_settings_free(s);
    gpiod_chip_close(chip);
    if (!p.req_)
      throw std::runtime_error(std::string("failed to request GPIO '") + spec +
                               "': " + std::strerror(req_errno) +
                               " (run with sudo? pin in use?)");
    return p;
  }

  void set(int v) {
    if (gpiod_line_request_set_value(req_, offset_,
                                     v ? GPIOD_LINE_VALUE_ACTIVE
                                       : GPIOD_LINE_VALUE_INACTIVE) < 0)
      throw MotorFault("GPIO write failed: " +
                       std::string(std::strerror(errno)));
  }
  // For error paths: never throws.
  void try_set(int v) noexcept {
    if (req_)
      gpiod_line_request_set_value(req_, offset_,
                                   v ? GPIOD_LINE_VALUE_ACTIVE
                                     : GPIOD_LINE_VALUE_INACTIVE);
  }

private:
  gpiod_line_request *req_ = nullptr;
  unsigned int offset_ = 0;
};

void sleep_until(timespec &t, long ns) {
  t.tv_nsec += ns;
  while (t.tv_nsec >= 1000000000L) {
    t.tv_nsec -= 1000000000L;
    t.tv_sec++;
  }
  clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &t, nullptr);
}

class Motor {
public:
  explicit Motor(const MotorPins &p)
      : face(p.face), en_(open_enable(p)), step_(Pin::open(p.step, 0)),
        dir_(Pin::open(p.dir, 0)) {}

  void enable() {
    en_.set(0);
    std::this_thread::sleep_for(ENABLE_DELAY);
  }
  void disable() { en_.set(1); }
  void try_disable() noexcept { en_.try_set(1); }

  void move(long steps, bool cw, const std::atomic<bool> *abort) {
    dir_.set(cw != INVERT_DIR ? 1 : 0);
    timespec ts{0, 5000};
    nanosleep(&ts, nullptr);

    timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    for (long i = 0; i < steps; i++) {
      if (abort && abort->load(std::memory_order_relaxed))
        throw MotionAborted();
      const long to_end = steps - i;
      const long ramp = (i < to_end) ? i : to_end;
      const double sps =
          (ramp < ACCEL_STEPS)
              ? START_SPS + static_cast<double>(MAX_SPS - START_SPS) * ramp /
                                ACCEL_STEPS
              : MAX_SPS;
      const long period_ns = static_cast<long>(1e9 / sps);

      step_.set(1);
      sleep_until(t, period_ns / 2);
      step_.set(0);
      sleep_until(t, period_ns - period_ns / 2);
    }
  }

  const char face;

private:
  static Pin open_enable(const MotorPins &p) {
    if (!p.en)
      throw std::runtime_error(std::string("no enable pin set for motor ") +
                               p.face);
    return Pin::open(p.en, 1); // start disabled
  }

  Pin en_, step_, dir_;
};

class GpioMotors final : public MotorController {
public:
  explicit GpioMotors(const std::atomic<bool> *abort) : abort_(abort) {
    sched_param sp{};
    sp.sched_priority = 80;
    if (sched_setscheduler(0, SCHED_FIFO, &sp) < 0)
      std::cerr << "warning: no realtime scheduling (run with sudo)"
                << std::endl;
    motors_.reserve(std::size(PINS));
    for (const auto &p : PINS)
      motors_.emplace_back(p);
  }

  ~GpioMotors() override { park(); }

  void run(const std::vector<FaceTurn> &turns) override {
    // Resolve every motor first so nothing moves if a face is unknown.
    std::vector<Motor *> targets;
    for (const FaceTurn &t : turns) {
      Motor *m = find(t.face);
      if (!m)
        throw MotorFault(std::string("no motor for face ") + t.face);
      targets.push_back(m);
    }
    try {
      for (size_t i = 0; i < turns.size(); ++i) {
        // Counterclockwise turns reverse the motor (DIR pin) rather than
        // turning 3x forward.
        const int q = turns[i].quarters;
        const int n = q < 0 ? -q : q;
        const bool cw = q > 0;
        std::cerr << "motor " << turns[i].face << ": " << n << " x 90deg "
                  << (cw ? "CW" : "CCW") << " (" << STEPS_PER_QUARTER * n
                  << " steps, +" << OVERSHOOT_STEPS << " overshoot)"
                  << std::endl;
        // Only the moving motor is powered; it stays enabled through the settle
        // time so it holds position while the face comes to rest.
        targets[i]->enable();
        targets[i]->move(STEPS_PER_QUARTER * n + OVERSHOOT_STEPS, cw, abort_);
        targets[i]->move(OVERSHOOT_STEPS, !cw, abort_);
        std::this_thread::sleep_for(SETTLE_TIME);
        targets[i]->disable();
      }
    } catch (...) {
      park();
      throw;
    }
  }

  void park() noexcept override {
    for (auto &m : motors_)
      m.try_disable();
  }

private:
  Motor *find(char face) {
    for (auto &m : motors_)
      if (m.face == face)
        return &m;
    return nullptr;
  }

  const std::atomic<bool> *abort_;
  std::vector<Motor> motors_;
};

} // namespace

std::unique_ptr<MotorController>
make_gpio_motors(const std::atomic<bool> *abort) {
  return std::make_unique<GpioMotors>(abort);
}

bool gpio_motors_available() { return true; }

} // namespace hal

#else // !HAL_HAVE_GPIOD

namespace hal {

std::unique_ptr<MotorController> make_gpio_motors(const std::atomic<bool> *) {
  throw std::runtime_error("this build has no GPIO motor support (libgpiod not "
                           "found); use --dry-run");
}

bool gpio_motors_available() { return false; }

} // namespace hal

#endif
