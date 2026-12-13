#pragma once

#include <chrono>
#include <cstdint>
#include <cstdio>
#include <ctime>

namespace rinbo_diagnostics {
// Observation only. No sleep, ROS publication, control decisions or allocation
// on the fast path. Wall time includes blocking/descheduling; thread CPU time
// helps distinguish that from computation, but does not identify the cause.
class ExecutionTiming {
public:
    explicit ExecutionTiming(const char* scope, const char* stage,
                             uint32_t sequence = 0) noexcept
        : scope_(scope), stage_(stage), longest_stage_(stage), sequence_(sequence),
          start_(Clock::now()), stage_start_(start_), cpu_start_(cpu_seconds()) {}
    ExecutionTiming(const ExecutionTiming&) = delete;
    ExecutionTiming& operator=(const ExecutionTiming&) = delete;

    void next(const char* stage) noexcept {
        const auto now = Clock::now();
        complete_stage(now);
        stage_ = stage;
        stage_start_ = now;
    }
    ~ExecutionTiming() noexcept {
        const auto now = Clock::now();
        complete_stage(now);
        const double total_ms = milliseconds(now - start_);
        if (total_ms < 50.0) return;  // Diagnostic threshold, not a watchdog.
        const double cpu_end = cpu_seconds();
        const double cpu_ms = cpu_start_ < 0 || cpu_end < 0 ? -1 : (cpu_end-cpu_start_)*1000;
        const auto stamp = std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::system_clock::now().time_since_epoch()).count();
        std::fprintf(stderr,
            "EXECUTION_DELAY scope=%s seq=%u wall_ms=%.3f cpu_ms=%.3f longest_stage=%s stage_ms=%.3f observed_ns=%lld\n",
            scope_, sequence_, total_ms, cpu_ms, longest_stage_, longest_ms_,
            static_cast<long long>(stamp));
    }
private:
    using Clock = std::chrono::steady_clock;
    static double milliseconds(Clock::duration d) noexcept {
        return std::chrono::duration<double, std::milli>(d).count();
    }
    static double cpu_seconds() noexcept {
        timespec ts{};
        return clock_gettime(CLOCK_THREAD_CPUTIME_ID, &ts) == 0
            ? ts.tv_sec + ts.tv_nsec*1e-9 : -1;
    }
    void complete_stage(Clock::time_point now) noexcept {
        const double ms = milliseconds(now - stage_start_);
        if (ms > longest_ms_) { longest_ms_ = ms; longest_stage_ = stage_; }
    }
    const char* scope_;
    const char* stage_;
    const char* longest_stage_;
    uint32_t sequence_;
    Clock::time_point start_, stage_start_;
    double cpu_start_, longest_ms_ = 0;
};
}  // namespace rinbo_diagnostics
