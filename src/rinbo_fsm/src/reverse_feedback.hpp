#pragma once

#include <cmath>
#include <cstdint>

namespace rinbo_fsm::tripod {
// Tripod coordinates already account for right/left encoder polarity.
// Observe adjacent samples only within a forward drive segment. Diagnostic
// only. Positive PWM describes a command, not measured driver torque.
struct ReverseFeedback {
    static constexpr double min_retreat = 1024.;
    static constexpr uint64_t min_ns = 10000000;
    static constexpr unsigned min_falls = 4;

    uint64_t peak_ns = 0, last_ns = 0;
    double peak = 0, previous = 0, peak_goal = 0, previous_goal = 0;
    unsigned falls = 0;
    bool reported = false;

    bool update(uint64_t ns, double actual, double goal, double speed, double pwm) {
        if (!ns || !std::isfinite(actual) || !std::isfinite(goal) ||
            !std::isfinite(speed) || !std::isfinite(pwm) || speed <= 0 || pwm <= 0) {
            *this = {};
            return false;
        }
        // Never infer continued reversal across a pause or a reference change.
        if (!last_ns || ns <= last_ns || ns-last_ns > min_ns ||
            goal < previous_goal || actual >= peak) {
            peak_ns = ns;
            peak = actual;
            peak_goal = goal;
            falls = 0;
            reported = false;
        } else if (actual < previous && falls < min_falls) {
            ++falls;
        }
        last_ns = ns;
        previous = actual;
        previous_goal = goal;
        if (reported || falls < min_falls || ns-peak_ns < min_ns ||
            goal <= peak_goal || peak-actual < min_retreat) return false;
        reported = true;
        return true;
    }
};
}  // namespace rinbo_fsm::tripod
