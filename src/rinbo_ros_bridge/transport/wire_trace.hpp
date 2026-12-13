#pragma once
#include <array>
#include <atomic>
#include <cstdint>
#include <ctime>
#include <sstream>
#include <string>

namespace rinbo_transport {
// Sidecar only. Never add these bytes to the device protocol.
inline uint64_t mono_ns() noexcept {
    timespec t{};
    clock_gettime(CLOCK_MONOTONIC, &t);
    return uint64_t(t.tv_sec)*1000000000ULL + t.tv_nsec;
}
struct Tag {
    uint64_t bridge=0, source_ns=0, enqueue_ns=0;
    uint32_t command=0, request=0, enable=0, dir=0;
};
struct Packet { std::string bytes; Tag tag; };

class WireTrace {
    struct Row { Tag tag; uint64_t begin, end; bool success; };
    std::array<Row,1024> ring{};
    unsigned count=0;
    std::atomic_flag busy=ATOMIC_FLAG_INIT;
    std::atomic<unsigned> lost{0};
public:
    // Multiple TCP peers can send concurrently. Never wait for logging.
    void record(const Tag& tag, uint64_t begin, uint64_t end, bool ok) noexcept {
        if (!tag.bridge) return;
        if (busy.test_and_set(std::memory_order_acquire)) { ++lost; return; }
        if (count<ring.size()) ring[count++]={tag,begin,end,ok};
        else ++lost;
        busy.clear(std::memory_order_release);
    }
    std::string drain() {
        std::array<Row,1024> batch;
        if (busy.test_and_set(std::memory_order_acquire)) return {};
        const unsigned n=count;
        for (unsigned i=0;i<n;++i) batch[i]=ring[i];
        count=0;
        busy.clear(std::memory_order_release);
        if (!n) return {};
        std::ostringstream out;
        const unsigned dropped=lost.load();
        for(unsigned i=0;i<n;++i) {
            auto& r=batch[i]; auto& t=r.tag;
            out<<t.bridge<<','<<t.command<<','<<t.request<<','<<t.source_ns<<','
               <<t.enqueue_ns<<','<<r.begin<<','<<r.end<<','<<r.success<<','
               <<t.enable<<','<<t.dir<<','<<dropped<<','<<(r.begin?1:0)<<'\n';
        }
        return out.str();
    }
};
// Core's detached workers can outlive the ROS executor.
inline WireTrace& wire_trace() { static auto* sink=new WireTrace; return *sink; }

template<class Socket> bool transmit(Socket& socket, const Packet& packet) {
    if (!packet.tag.bridge) return socket.Send(packet.bytes);
    const auto start=mono_ns();
    const bool ok=socket.Send(packet.bytes);
    wire_trace().record(packet.tag,start,mono_ns(),ok);
    return ok;
}
}
