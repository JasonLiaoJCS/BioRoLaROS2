#pragma once

#include <mutex>
#include <queue>
#include <utility>

namespace rinbo_transport {
// Preserve latest/replay semantics, but never let a slow consumer hold the
// incoming TCP queue and stop the socket reader from draining the connection.
template<class T, class Callback>
void dispatch_latest(std::mutex& mutex, const std::queue<T>& queue, Callback&& callback) {
    T message;
    {
        std::lock_guard<std::mutex> lock(mutex);
        if (queue.empty()) return;
        message = queue.back();
    }
    std::forward<Callback>(callback)(message);
}
}  // namespace rinbo_transport
