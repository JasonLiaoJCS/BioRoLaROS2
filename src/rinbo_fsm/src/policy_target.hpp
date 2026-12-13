#pragma once
#include "motion_effort.hpp"
#include "tripod_reference.hpp"
#include <array>
#include <cmath>
#include <stdexcept>

namespace rinbo_fsm::policy {
// Local socketpair protocol, IEEE754 doubles, native byte order on this host.
// Observation: sequence, steady source time, raw counts[6], raw velocity[6].
// Target: echoed sequence/time, ORIGINAL command issue time, vx, raw-count
// velocity[6], clipped-action fraction. A producer cannot renew a command by
// merely returning a new inference result.
using Observation = std::array<double, 14>;
using Target = std::array<double, 11>;
constexpr double command_timeout = .25;
constexpr double inference_timeout = .1;

inline void validate(const Target& t, double at, double sent_sequence) {
    for (double x : t) if (!std::isfinite(x)) throw std::runtime_error("nonfinite policy target");
    if (t[0] < 1 || t[0] > sent_sequence || std::floor(t[0]) != t[0] ||
        t[1] > at || at-t[1] >= inference_timeout)
        throw std::runtime_error("stale/future policy observation");
    if (t[2] < 0 || t[2] > at || (t[2] > 0 && at-t[2] >= command_timeout))
        throw std::runtime_error("RL command lease expired");
    if (!(t[3] == 0 || (t[3] > .1 && t[3] <= .45)))
        throw std::runtime_error("rig supports only zero or 0.10 < vx <= 0.45");
    if (t[3] != 0 && t[2] == 0) throw std::runtime_error("forward requires command lease");
    // Decoder's documented 30 rad/s semantic output envelope, counts/s here.
    const double bound = 30 * tripod::kCountsPerRevolution / (2*M_PI);
    for (int i=4; i<10; ++i) if (std::abs(t[i]) > bound + 1e-5)
        throw std::runtime_error("policy target exceeds decoder velocity envelope");
    if (t[10] < 0 || t[10] > 1) throw std::runtime_error("invalid saturation diagnostic");
}

struct Servo {
    std::array<double,6> position{}, velocity{}, pwm{};
    bool initialized = false;
    void reset(const std::array<double,6>& measured) {
        position=measured; velocity.fill(0); pwm.fill(0); initialized=true;
    }
    std::array<double,6> step(const std::array<double,6>& measured,
        const std::array<double,6>& measured_velocity, const std::array<double,6>& target_velocity,
        const std::array<bool,6>& masked, const MotionEffort& effort, double cap, double dt,
        bool enabled, bool slew=false, double slew_rate=250) {
        if (!initialized || !enabled) reset(measured);
        if (!enabled) return pwm;
        if (!std::isfinite(dt) || dt<=0 || dt>.1) throw std::runtime_error("invalid control dt");
        for (int i=0;i<6;++i) {
            if (!std::isfinite(measured[i]) || !std::isfinite(measured_velocity[i]) || !std::isfinite(target_velocity[i]))
                throw std::runtime_error("nonfinite feedback/target");
            if(masked[i]) {position[i]=measured[i];velocity[i]=pwm[i]=0;continue;}
            velocity[i]=target_velocity[i];
            position[i]+=velocity[i]*dt;
            const double raw=effort.command(position[i]-measured[i],velocity[i],measured_velocity[i]);
            if (!std::isfinite(raw)) throw std::runtime_error("nonfinite policy effort");
            double value=std::clamp(raw,-cap,cap);
            if(slew)value=std::clamp(value,pwm[i]-slew_rate*dt,pwm[i]+slew_rate*dt);
            pwm[i]=value;
        }
        return pwm;
    }
};
} // namespace rinbo_fsm::policy
