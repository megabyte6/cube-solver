#include <iostream>
#include <string>
#include <thread>

#include "hal/motors.hpp"

namespace hal {

namespace {

class DryRunMotors final : public MotorController {
   public:
    DryRunMotors(std::chrono::milliseconds per_turn, int fault_after, const std::atomic<bool>* abort)
        : per_turn_(per_turn), fault_after_(fault_after), abort_(abort) {}

    void run(const std::vector<FaceTurn>& turns) override {
        for (const FaceTurn& t : turns) {
            ++count_;
            if (fault_after_ > 0 && count_ == fault_after_)
                throw MotorFault(std::string("simulated fault on ") + t.face + " motor");
            const int n = t.quarters < 0 ? -t.quarters : t.quarters;
            std::cerr << "[dry-run] " << t.face << ": " << n << " x 90deg " << (t.quarters > 0 ? "CW" : "CCW")
                      << std::endl;
            // Sleep in small slices so an abort is noticed promptly, like the real step loop.
            const auto end = std::chrono::steady_clock::now() + per_turn_;
            do {
                if (abort_ && abort_->load()) throw MotionAborted();
                std::this_thread::sleep_for(std::min<std::chrono::steady_clock::duration>(
                    std::chrono::milliseconds(5), end - std::chrono::steady_clock::now()));
            } while (std::chrono::steady_clock::now() < end);
        }
    }

    void park() noexcept override { std::cerr << "[dry-run] motors parked" << std::endl; }

   private:
    std::chrono::milliseconds per_turn_;
    int fault_after_;
    const std::atomic<bool>* abort_;
    int count_ = 0;
};

}  // namespace

std::unique_ptr<MotorController> make_dry_run_motors(std::chrono::milliseconds per_turn, int fault_after,
                                                     const std::atomic<bool>* abort) {
    return std::make_unique<DryRunMotors>(per_turn, fault_after, abort);
}

}  // namespace hal
