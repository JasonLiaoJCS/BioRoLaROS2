#pragma once

#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <functional>
#include <mutex>
#include <thread>
#include <utility>

namespace rinbo_fsm {

// Lossy mailbox for display ONLY. The producer never waits for I/O or space.
// Faults, controller telemetry and the pre-fault history do not use this queue.
template<typename Sample>
class LatestProgress {
public:
    using Sink = std::function<void(const Sample&, uint64_t)>;
    explicit LatestProgress(Sink sink) : sink_(std::move(sink)), worker_([this]{ run(); }) {}
    LatestProgress(const LatestProgress&) = delete;
    LatestProgress& operator=(const LatestProgress&) = delete;
    ~LatestProgress() {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            stopping_ = true;
        }
        wake_.notify_one();
        worker_.join();
    }

    void offer(const Sample& sample) {
        std::unique_lock<std::mutex> lock(mutex_, std::try_to_lock);
        if (!lock) { ++skipped_; return; }
        if (pending_) ++skipped_;
        sample_ = sample;
        pending_ = true;
        lock.unlock();
        wake_.notify_one();
    }

    void cancel() { cancelled_.store(true); }
    uint64_t skipped() const { return skipped_.load(); }

private:
    void run() {
        Sample local{};
        for (;;) {
            {
                std::unique_lock<std::mutex> lock(mutex_);
                wake_.wait(lock, [this]{ return pending_ || stopping_; });
                if (!pending_) return;
                std::swap(local, sample_);
                pending_ = false;
            }
            if (!cancelled_.load()) {
                try { sink_(local, skipped_.load()); }
                catch (...) { ++skipped_; }  // A failed display must not terminate the process.
            }
        }
    }

    Sink sink_;
    std::mutex mutex_;
    std::condition_variable wake_;
    Sample sample_{};
    bool pending_ = false;
    bool stopping_ = false;
    std::atomic<bool> cancelled_{false};
    std::atomic<uint64_t> skipped_{0};
    std::thread worker_;
};
}  // namespace rinbo_fsm
