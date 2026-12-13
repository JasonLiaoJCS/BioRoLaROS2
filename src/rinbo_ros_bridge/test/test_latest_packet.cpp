#include <algorithm>
#include <cstdio>
#include "wire_trace.hpp"
#include "latest_packet.hpp"
#include "latest_dispatch.hpp"
#include <gtest/gtest.h>
#include <chrono>
#include <future>
#include <thread>
#include <vector>

using namespace std::chrono_literals;

TEST(LatestPacket, EmptyQueueDoesNotSendAndLatestPacketIsRetained) {
    std::mutex mutex;
    std::queue<std::string> queue;
    std::vector<std::string> sent;
    auto send = [&](const std::string& s) { sent.push_back(s); return true; };
    EXPECT_TRUE(rinbo_transport::send_latest_packet(mutex, queue, send));
    EXPECT_TRUE(sent.empty());
    queue.push("old"); queue.push("latest");
    EXPECT_TRUE(rinbo_transport::send_latest_packet(mutex, queue, send));
    EXPECT_TRUE(rinbo_transport::send_latest_packet(mutex, queue, send));
    EXPECT_EQ(sent, (std::vector<std::string>{"latest", "latest"}));
    EXPECT_EQ(queue.size(), 2U);
}

TEST(LatestPacket, BlockedSocketDoesNotBlockEnqueueingStop) {
    std::mutex mutex;
    std::queue<std::string> queue;
    queue.push("active");
    std::promise<void> entered, release;
    auto blocked = release.get_future().share();
    auto sending = std::async(std::launch::async, [&] {
        return rinbo_transport::send_latest_packet(mutex, queue,
            [&](const std::string& s) {
                entered.set_value();
                blocked.wait();
                return s == "active";  // Snapshot must survive queue mutation.
            });
    });
    entered.get_future().wait();
    auto stopping = std::async(std::launch::async, [&] {
        std::lock_guard<std::mutex> lock(mutex);
        queue.push("stop");
    });
    const auto status = stopping.wait_for(200ms);
    release.set_value();  // Always release before asserting, including failure.
    stopping.get();
    EXPECT_TRUE(sending.get());
    EXPECT_EQ(status, std::future_status::ready);
    std::string next;
    EXPECT_TRUE(rinbo_transport::send_latest_packet(mutex, queue,
        [&](const std::string& s) { next=s; return true; }));
    EXPECT_EQ(next, "stop");
}

TEST(LatestPacket, FailedSendRetainsFailureAndReleasesQueue) {
    std::mutex mutex;
    std::queue<std::string> queue;
    queue.push("packet");
    EXPECT_FALSE(rinbo_transport::send_latest_packet(mutex, queue,
        [](const std::string&) { return false; }));
    ASSERT_TRUE(mutex.try_lock());
    mutex.unlock();
    EXPECT_EQ(queue.back(), "packet");
}

TEST(LatestDispatch, BlockedCallbackDoesNotBlockFreshFeedbackReception) {
    std::mutex mutex;
    std::queue<int> queue;
    queue.push(1);
    std::promise<void> entered, release;
    auto blocked = release.get_future().share();
    int snapshot = 0;
    auto consumer = std::async(std::launch::async, [&] {
        rinbo_transport::dispatch_latest(mutex, queue, [&](int message) {
            entered.set_value();
            blocked.wait();
            snapshot = message;
        });
    });
    entered.get_future().wait();
    auto receiver = std::async(std::launch::async, [&] {
        std::lock_guard<std::mutex> lock(mutex);
        queue.push(2);
    });
    auto status = receiver.wait_for(200ms);
    release.set_value();
    receiver.get(); consumer.get();
    EXPECT_EQ(status, std::future_status::ready);
    EXPECT_EQ(snapshot, 1);
    rinbo_transport::dispatch_latest(mutex, queue, [&](int message) { snapshot = message; });
    EXPECT_EQ(snapshot, 2);
}

TEST(LatestDispatch, EmptyAndRepeatedLatestPreserveExistingSemantics) {
    std::mutex mutex;
    std::queue<int> queue;
    std::vector<int> observed;
    auto callback = [&](int message) { observed.push_back(message); };
    rinbo_transport::dispatch_latest(mutex, queue, callback);
    EXPECT_TRUE(observed.empty());
    queue.push(1); queue.push(2);
    rinbo_transport::dispatch_latest(mutex, queue, callback);
    rinbo_transport::dispatch_latest(mutex, queue, callback);
    EXPECT_EQ(observed, (std::vector<int>{2, 2}));
}

TEST(LatestPacket, BlockedFeedbackSocketDoesNotFreezeDeviceLoopOrOff) {
    // sbRIO performs FPGA writes, then queues telemetry in the same device
    // loop. A blocked telemetry sender used to stall the next all-off write.
    std::mutex telemetry_mutex, device_mutex;
    std::queue<std::string> telemetry;
    telemetry.push("feedback");
    std::promise<void> entered, release;
    auto blocked = release.get_future().share();
    auto sender = std::async(std::launch::async, [&] {
        return rinbo_transport::send_latest_packet(telemetry_mutex, telemetry,
            [&](const std::string&) { entered.set_value(); blocked.wait(); return true; });
    });
    entered.get_future().wait();
    auto device = std::async(std::launch::async, [&] {
        bool relay_on = true;
        for (int iteration = 0; iteration != 2; ++iteration) {
            std::lock_guard<std::mutex> lock(device_mutex);
            if (iteration == 1) relay_on = false;  // queued operator all-off
            std::lock_guard<std::mutex> queue_lock(telemetry_mutex);
            telemetry.push(relay_on ? "on" : "off");
        }
        return relay_on;
    });
    auto status = device.wait_for(200ms);
    release.set_value();
    EXPECT_FALSE(device.get());
    EXPECT_TRUE(sender.get());
    EXPECT_EQ(status, std::future_status::ready);
}

TEST(LatestPacket, TraceDoesNotChangeBytesOrHideSendFailure) {
    using namespace rinbo_transport;
    struct Fake {
        bool ok=true;
        bool Send(const std::string& bytes) { EXPECT_EQ(bytes,"abc"); return ok; }
    } socket;
    Packet p{"abc",{}};
    EXPECT_TRUE(transmit(socket,p));
    EXPECT_TRUE(wire_trace().drain().empty());
    p.tag={20,101,102,3,9,63,18};
    wire_trace().record(p.tag,0,0,false);
    EXPECT_TRUE(transmit(socket,p));
    socket.ok=false;
    EXPECT_FALSE(transmit(socket,p));
    const auto rows=wire_trace().drain();
    EXPECT_EQ(rows.find("20,3,9,101,102,0,0,0,63,18,0,0\n"),0u);
    EXPECT_NE(rows.find(",1,63,18,0,1\n"),std::string::npos);
    EXPECT_NE(rows.find(",0,63,18,0,1\n"),std::string::npos);
    EXPECT_TRUE(wire_trace().drain().empty());
}

TEST(WireTrace, MultipleWritersAndConsumerPreserveIdentitiesAcrossWrap) {
    rinbo_transport::WireTrace trace;
    std::atomic<unsigned> done{0};
    constexpr unsigned rounds=6, per_writer=1000;
    for(unsigned round=0;round<rounds;++round) {
        done=0;
        std::vector<std::thread> threads;
        for(unsigned id=1;id<=4;++id) threads.emplace_back([&,id]{
            for(unsigned n=0;n<per_writer;++n) {
                rinbo_transport::Tag tag;
                tag.bridge=id;
                tag.command=n;
                tag.request=id*10000+n;
                trace.record(tag,1,2,true);
            }
            ++done;
        });
        std::string rows;
        while(done<4) rows+=trace.drain();
        for(auto& thread:threads) thread.join();
        for(;;) {auto batch=trace.drain();if(batch.empty()) break;rows+=batch;}
        std::istringstream input(rows);
        std::string row;
        unsigned next[5]{};
        while(std::getline(input,row)) {
            unsigned id,n,req;
            ASSERT_EQ(std::sscanf(row.c_str(),"%u,%u,%u",&id,&n,&req),3);
            ASSERT_GE(id,1u); ASSERT_LE(id,4u);
            ASSERT_EQ(n,next[id]++);
            ASSERT_EQ(req,id*10000+n);
        }
        for(unsigned id=1;id<=4;id++) EXPECT_EQ(next[id],per_writer);
    }
}

TEST(WireTrace, SaturationCountedAndQueueReusable) {
    rinbo_transport::WireTrace trace;
    rinbo_transport::Tag tag; tag.bridge=42;
    for(unsigned i=0;i<8193;i++) trace.record(tag,0,0,false);
    size_t received=0;
    for(;;) {
        const auto rows=trace.drain();
        if(rows.empty()) break;
        EXPECT_NE(rows.find(",1,0\n"),std::string::npos);
        received+=std::count(rows.begin(),rows.end(),'\n');
    }
    EXPECT_EQ(received,8192u);
    trace.record(tag,0,0,false);
    EXPECT_FALSE(trace.drain().empty());
}
