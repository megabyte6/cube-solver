// cube_motors.cpp - 6x NEMA17 + TMC2209 (STEP/DIR mode) on BeagleY-AI
// Written for libgpiod v2 (2.x).
//
// Build:  g++ -O2 -std=c++17 cube_motors.cpp -lgpiod -o cube_motors
// Run:    sudo ./cube_motors U        (90 deg clockwise)
//         sudo ./cube_motors U-       (90 deg counter-clockwise)
//         sudo ./cube_motors F2       (180 deg)
//         sudo ./cube_motors R U- F2  (sequence)
//
// Pin specs below are either a line NAME as shown by `gpioinfo`
// (e.g. "GPIO17") or "chipNumber:offset" (e.g. "1:14" = /dev/gpiochip1 line 14).
// Check with:  gpioinfo | grep -i gpio17
//
// Overshoot: if the cube face doesn't reach a full 90 deg because of slop in the
// coupling, each move turns OVERSHOOT_DEG extra and then turns back by the same
// amount. The net motor movement is exactly 90 deg per quarter turn (no drift),
// but the extra push takes up the slop so the face settles on its detent.
// Set OVERSHOOT_DEG to 0 to turn it off.

#include <gpiod.h>
#include <sched.h>
#include <time.h>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

// ---------------- Configuration ----------------
static const int    FULL_STEPS_PER_REV = 200;   // 1.8 deg NEMA17
static const int    MICROSTEPS         = 8;     // MS1=GND, MS2=GND -> 1/8
static const double GEAR_RATIO         = 1.0;   // motor turns per face turn (direct drive = 1)

static const double OVERSHOOT_DEG = 10.0;       // extra degrees per move, then returned (0 = off)
static const int    PAUSE_MS      = 1000;       // pause between moves, in milliseconds

static const int    START_SPS   = 200;   // start speed, steps/sec
static const int    MAX_SPS     = 600;   // cruise speed, steps/sec (lower it, e.g. 800, if steps are lost)
static const int    ACCEL_STEPS = 300;   // steps used to ramp up / down

static const char*  EN_PIN = "GPIO22";   // shared enable for all drivers (LOW = on)

// invert = true flips that motor's direction (for motors that turn the wrong way)
struct MotorPins { char face; const char* step; const char* dir; bool invert; };
static const MotorPins PINS[] = {
    {'U', "GPIO17", "GPIO27", false},
    {'D', "GPIO23", "GPIO24", false},
    {'F', "GPIO5",  "GPIO6",  false},
    {'B', "GPIO13", "GPIO19", true},
    {'L', "GPIO26", "GPIO16", true},
    {'R', "GPIO20", "GPIO21", false},
};
// -----------------------------------------------

struct Pin {
    gpiod_line_request* req = nullptr;
    unsigned int offset = 0;
    void set(int v) {
        gpiod_line_request_set_value(req, offset,
            v ? GPIOD_LINE_VALUE_ACTIVE : GPIOD_LINE_VALUE_INACTIVE);
    }
};

static Pin openPin(const char* spec, int initial) {
    gpiod_chip* chip = nullptr;
    int off = -1;

    const char* colon = strchr(spec, ':');
    if (colon) {                                   // "chip:offset"
        std::string path = "/dev/gpiochip" + std::string(spec, colon - spec);
        chip = gpiod_chip_open(path.c_str());
        off = atoi(colon + 1);
    } else {                                       // search all chips by line name
        for (int i = 0; i < 16 && !chip; i++) {
            std::string path = "/dev/gpiochip" + std::to_string(i);
            gpiod_chip* c = gpiod_chip_open(path.c_str());
            if (!c) continue;
            int o = gpiod_chip_get_line_offset_from_name(c, spec);
            if (o >= 0) { chip = c; off = o; }
            else gpiod_chip_close(c);
        }
    }
    if (!chip || off < 0) {
        fprintf(stderr, "Cannot find GPIO '%s'. Check names with: gpioinfo | grep -i gpio\n", spec);
        exit(1);
    }

    gpiod_line_settings* s = gpiod_line_settings_new();
    gpiod_line_settings_set_direction(s, GPIOD_LINE_DIRECTION_OUTPUT);
    gpiod_line_settings_set_output_value(s,
        initial ? GPIOD_LINE_VALUE_ACTIVE : GPIOD_LINE_VALUE_INACTIVE);
    gpiod_line_config* lc = gpiod_line_config_new();
    unsigned int offs[1] = { (unsigned int)off };
    gpiod_line_config_add_line_settings(lc, offs, 1, s);
    gpiod_request_config* rc = gpiod_request_config_new();
    gpiod_request_config_set_consumer(rc, "cube");

    Pin p;
    p.req = gpiod_chip_request_lines(chip, rc, lc);
    p.offset = (unsigned int)off;
    gpiod_request_config_free(rc);
    gpiod_line_config_free(lc);
    gpiod_line_settings_free(s);
    gpiod_chip_close(chip);
    if (!p.req) {
        fprintf(stderr, "Failed to request '%s' (run with sudo? pin in use?)\n", spec);
        exit(1);
    }
    return p;
}

static void sleepUntil(timespec& t, long ns) {
    t.tv_nsec += ns;
    while (t.tv_nsec >= 1000000000L) { t.tv_nsec -= 1000000000L; t.tv_sec++; }
    clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &t, nullptr);
}

class Motor {
public:
    char face;
    Motor(const MotorPins& p) : face(p.face), invert_(p.invert) {
        step_ = openPin(p.step, 0);
        dir_  = openPin(p.dir, 0);
    }
    // cw = true -> clockwise (per-motor invert flag handles motors wired the other way)
    void move(long steps, bool cw) {
        if (steps <= 0) return;
        dir_.set((cw != invert_) ? 1 : 0);
        timespec ts{0, 5000}; nanosleep(&ts, nullptr);   // DIR setup time

        timespec t; clock_gettime(CLOCK_MONOTONIC, &t);
        for (long i = 0; i < steps; i++) {
            long toEnd = steps - i;
            long ramp  = (i < toEnd) ? i : toEnd;
            double sps = (ramp < ACCEL_STEPS)
                ? START_SPS + (double)(MAX_SPS - START_SPS) * ramp / ACCEL_STEPS
                : MAX_SPS;
            long period_ns = (long)(1e9 / sps);

            step_.set(1);
            sleepUntil(t, period_ns / 2);
            step_.set(0);
            sleepUntil(t, period_ns - period_ns / 2);
        }
    }
private:
    Pin step_, dir_;
    bool invert_;
};

int main(int argc, char** argv) {
    if (argc < 2) { fprintf(stderr, "Usage: %s U F2 R- ...\n", argv[0]); return 1; }

    sched_param sp{}; sp.sched_priority = 80;
    if (sched_setscheduler(0, SCHED_FIFO, &sp) < 0)
        fprintf(stderr, "Warning: no realtime scheduling (run with sudo)\n");

    Pin en = openPin(EN_PIN, 1);       // start disabled (HIGH)
    std::vector<Motor> motors;
    for (auto& p : PINS) motors.emplace_back(p);

    const long stepsPerQuarter =
        (long)(FULL_STEPS_PER_REV * MICROSTEPS * GEAR_RATIO / 4.0 + 0.5);  // 90 deg
    const long overshootSteps =
        (long)(FULL_STEPS_PER_REV * MICROSTEPS * GEAR_RATIO * OVERSHOOT_DEG / 360.0 + 0.5);

    en.set(0);                          // enable drivers
    for (int a = 1; a < argc; a++) {
        std::string m = argv[a];
        char face = m[0];
        int quarters = 1; bool cw = true;
        if (m.size() > 1) {
            if (m[1] == '2') quarters = 2;
            else if (m[1] == '-' || m[1] == '\'') cw = false;
        }
        bool found = false;
        for (auto& mo : motors) if (mo.face == face) {
            printf("%s: %d x 90deg %s (%ld steps, +%ld overshoot)\n", m.c_str(), quarters,
                   cw ? "CW" : "CCW", stepsPerQuarter * quarters, overshootSteps);
            mo.move(stepsPerQuarter * quarters + overshootSteps, cw);   // go a bit past 90
            mo.move(overshootSteps, !cw);                               // come back to exactly 90
            found = true;
        }
        if (!found) fprintf(stderr, "Unknown face '%c'\n", face);
        timespec ts{PAUSE_MS / 1000, (PAUSE_MS % 1000) * 1000000L};   // wait between moves
        nanosleep(&ts, nullptr);
    }
    en.set(1);                          // disable drivers
    return 0;
}

