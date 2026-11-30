// Bench-test tool: turn faces directly, without the solver or the Python protocol.
//
//   cube_motor U F2 R- B'        (X = 90° clockwise, X2 = 180°, X- or X' = 90° counterclockwise)
//   cube_motor --dry-run U R2    (log only, no GPIO)
//
// The motor driver itself (pins, step timing, acceleration ramp) lives in hal/src/gpio_motors.cpp.

#include <cstdio>
#include <string>
#include <vector>

#include "hal/motors.hpp"

int main(int argc, char** argv) {
    bool dry_run = false;
    std::vector<hal::FaceTurn> turns;
    for (int a = 1; a < argc; a++) {
        const std::string m = argv[a];
        if (m == "--dry-run") {
            dry_run = true;
            continue;
        }
        const char face = m[0];
        if (std::string("UDFBLR").find(face) == std::string::npos || m.size() > 2) {
            std::fprintf(stderr, "Unknown move '%s'\n", m.c_str());
            continue;
        }
        int quarters = 1;
        if (m.size() > 1) {
            if (m[1] == '2')
                quarters = 2;
            else if (m[1] == '-' || m[1] == '\'')
                quarters = -1;  // one quarter turn in reverse, not three forward
        }
        turns.push_back({face, quarters});
    }
    if (turns.empty()) {
        std::fprintf(stderr, "Usage: %s [--dry-run] U F2 R- ...\n", argv[0]);
        return 1;
    }

    try {
        auto motors = dry_run ? hal::make_dry_run_motors() : hal::make_gpio_motors();
        motors->run(turns);
        motors->park();
    } catch (const std::exception& e) {
        std::fprintf(stderr, "%s\n", e.what());
        return 1;
    }
    return 0;
}
