#pragma once
#include "manual_motion.hpp"

namespace rinbo_manual {
// Diagnostic only. Integrate a raised cosine velocity, continuous even at
// segment boundaries. R3 raw decreases in the Tripod forward direction.
inline Sample r3_sweep(double elapsed, double start) {
    constexpr double w = 1.57079632679489661923;
    if (!std::isfinite(start) || !std::isfinite(elapsed) || elapsed < 0)
        throw std::invalid_argument("R3 invalid time or reference");
    double distance = 90, speed = 0;
    if (elapsed < 2) {
        distance = 4.5*(elapsed-std::sin(w*elapsed)/w);
        speed = 4.5*(1-std::cos(w*elapsed));
    } else if (elapsed < 14) {
        const double t = elapsed-2;
        distance = 9+6*t+3*std::sin(w*t)/w;
        speed = 6+3*std::cos(w*t);
    } else if (elapsed < 16) {
        const double t = elapsed-14;
        distance = 81+4.5*(t+std::sin(w*t)/w);
        speed = 4.5*(1+std::cos(w*t));
    }
    Sample s{};
    s.position[5] = start-distance;
    s.velocity[5] = -speed;
    s.done = elapsed >= 17;
    return s;
}

struct R3Monitor {
    double furthest = 0, anchor = 0, age = 0;
    const char* observe(double progress, double dt) {
        if (!std::isfinite(progress) || !(dt > 0 && dt <= 0.030))
            return "R3 回授無效或間隔超過 30 ms";
        furthest = std::max(progress, furthest);
        if (furthest-progress >= 0.5) return "R3 編碼器從最遠點回退達 0.5 度";
        if (progress > 92) return "R3 超出診斷行程";
        age += dt;
        if (age >= 0.010) {
            if (std::abs(progress-anchor) > 30*age) return "R3 回讀速度超過 30 度/秒";
            age = 0;
            anchor = progress;
        }
        return nullptr;
    }
};
}
