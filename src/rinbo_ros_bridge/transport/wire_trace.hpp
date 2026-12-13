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
    // Multiple producers, one ROS timer consumer. Reserve independently
    // from publishing so a paused writer cannot expose a half-written row.
    struct Slot {
        Row row{};
        std::atomic<bool> ready{false};
    };
    static constexpr uint64_t capacity=8192;
    static constexpr unsigned batch_limit=1024; // keep ROS batch below 200 kB
    std::array<Slot,capacity> ring{};
    alignas(64) std::atomic<uint64_t> head{0};
    alignas(64) std::atomic<int> available{capacity};
    alignas(64) uint64_t tail=0;  // single timer consumer
    std::atomic<uint64_t> lost{0};
    static_assert(std::atomic<uint64_t>::is_always_lock_free && std::atomic<int>::is_always_lock_free);
public:
    // No blocking, allocation, or disk access on enqueue/TCP threads.
    void record(const Tag& tag, uint64_t begin, uint64_t end, bool ok) noexcept {
        if (!tag.bridge) return;
        // Take a capacity credit *before* allocating a FIFO ticket. Failed
        // reservations never leave holes, and producers never retry a lock.
        if(available.fetch_sub(1,std::memory_order_acquire)<=0) {
            available.fetch_add(1,std::memory_order_release);
            lost.fetch_add(1,std::memory_order_relaxed);
            return;
        }
        // Pass slot-reuse synchronization along the ticket chain, even if a
        // producer was preempted between reserving credit and taking a ticket.
        const auto ticket=head.fetch_add(1,std::memory_order_acq_rel);
        auto& slot=ring[ticket%capacity];
        slot.row={tag,begin,end,ok};
        slot.ready.store(true,std::memory_order_release);
    }
    std::string drain() {
        const auto end=head.load(std::memory_order_relaxed);
        if(tail==end) return {};
        std::ostringstream out;
        const auto dropped=lost.load(std::memory_order_relaxed);
        for(unsigned i=0;i<batch_limit && tail!=end;++i) {
            auto& slot=ring[tail%capacity];
            if(!slot.ready.load(std::memory_order_acquire)) break;
            const auto& r=slot.row;
            const auto& t=r.tag;
            out<<t.bridge<<','<<t.command<<','<<t.request<<','<<t.source_ns<<','
               <<t.enqueue_ns<<','<<r.begin<<','<<r.end<<','<<r.success<<','
               <<t.enable<<','<<t.dir<<','<<dropped<<','<<(r.begin?1:0)<<'\n';
            slot.ready.store(false,std::memory_order_relaxed);
            ++tail;
            available.fetch_add(1,std::memory_order_release);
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
