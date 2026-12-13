#pragma once

#include <mutex>
#include <queue>
#include <string>
#include <utility>

namespace rinbo_transport {
// Retain Core's latest-packet/retransmission behavior. A slow socket must not
// hold the producer queue mutex: in particular, enqueueing stop must not wait
// for a previous socket send. An in-flight packet is still NOT a device ACK.
template<class Send>
bool send_latest_packet(std::mutex& mutex, const std::queue<std::string>& queue,
                        Send&& send) {
    std::string packet;
    {
        std::lock_guard<std::mutex> lock(mutex);
        if (queue.empty()) return true;
        packet = queue.back();
    }
    return std::forward<Send>(send)(packet);
}
}  // namespace rinbo_transport
