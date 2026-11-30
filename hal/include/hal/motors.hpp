// Motor control interface: one stepper motor per face.
#pragma once

#include <atomic>
#include <chrono>
#include <memory>
#include <stdexcept>
#include <vector>

namespace hal {

// A single face turn. quarters: 1 = 90° clockwise, 2 = 180°, -1 = 90° counterclockwise,
// clockwise as seen when looking directly at that face (standard Singmaster convention).
struct FaceTurn {
    char face;  // one of U D L R F B
    int quarters;
};

// A motor stalled, timed out or reported an error. Motors are stopped; cube position unknown.
class MotorFault : public std::runtime_error {
   public:
    using std::runtime_error::runtime_error;
};

// Motion was cut short because the abort flag was raised (e.g. the controlling process died).
class MotionAborted : public std::runtime_error {
   public:
    MotionAborted() : std::runtime_error("motion aborted") {}
};

class MotorController {
   public:
    virtual ~MotorController() = default;

    // Run the turns in order. Blocks until the motors have fully stopped.
    // Throws MotorFault on a hardware error, MotionAborted if the abort flag is raised.
    virtual void run(const std::vector<FaceTurn>& turns) = 0;

    // Stop and disable all motors. Safe to call repeatedly and from error paths.
    virtual void park() noexcept = 0;
};

// Logs every turn to stderr instead of moving anything. `per_turn` simulates motion time.
// If fault_after > 0, the fault_after-th turn throws MotorFault (for testing error handling).
std::unique_ptr<MotorController> make_dry_run_motors(std::chrono::milliseconds per_turn = {},
                                                     int fault_after = 0,
                                                     const std::atomic<bool>* abort = nullptr);

// Real stepper motors via libgpiod. Throws std::runtime_error if the GPIO lines cannot be opened
// or the HAL was built without libgpiod.
std::unique_ptr<MotorController> make_gpio_motors(const std::atomic<bool>* abort = nullptr);

// Whether this build includes the libgpiod backend.
bool gpio_motors_available();

}  // namespace hal
