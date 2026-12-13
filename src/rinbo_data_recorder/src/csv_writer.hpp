#pragma once
#include <array>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <filesystem>
#include <fstream>
#include <mutex>
#include <string>
#include <stdexcept>
#include <thread>
#include <utility>

namespace recorder {
// The single ROS executor supplies complete lines. Only the worker touches
// open streams during recording. Checkpoint uses its own descriptors.
class CsvWriter {
public:
    enum Channel { summary, events, commands, power, controller, motor, transport, count };
    static constexpr std::array<const char*,count> names{
        "summary.csv","events.csv","commands.csv","power_samples.csv",
        "controller_samples.csv","motor_samples.csv","transport.csv"};
    static constexpr size_t byte_limit=16*1024*1024;
    static constexpr size_t item_limit=16384;

    CsvWriter() { for(auto& value:written_) value.store(0); }
    ~CsvWriter() { close(); }
    bool active() const { return thread_.joinable(); }
    const char* error() const { return error_.load(); }
    size_t rows(Channel channel) const { return written_[channel].load(); }
    size_t pending() {
        std::lock_guard<std::mutex> lock(mutex_);
        return submitted_-completed_;
    }

    void open(const std::filesystem::path& dir) {
        if(active()) throw std::logic_error("CSV writer already running");
        error_=nullptr;
        stopping_=urgent_=false;
        submitted_=completed_=buffered_=0;
        pending_.clear();
        for(size_t i=0;i<count;++i) {
            written_[i]=0;
            streams_[i].open(dir/names[i]);
            if(!streams_[i]) {
                error_="csv_open_failed";
                close();
                return;
            }
        }
        thread_=std::thread([this]{run();});
    }

    // Never wait for disk. On overload refuse the new item, preserve queued
    // items, and latch an error so this run cannot get a clean checkpoint.
    void append(Channel channel, std::string data, size_t rows=1) {
        std::lock_guard<std::mutex> lock(mutex_);
        if(error() || stopping_) return;
        if(data.size()>byte_limit-buffered_ || submitted_-completed_>=item_limit) {
            error_="csv_queue_full";
            return;
        }
        pending_.push_back({channel,std::move(data),rows});
        buffered_+=pending_.back().data.size();
        ++submitted_;
        if(channel==events || pending_.size()>=128) urgent_=true;
        if(pending_.size()==1 || urgent_) wake_.notify_one();
    }

    void request_flush() {
        std::lock_guard<std::mutex> lock(mutex_);
        urgent_=true;
        wake_.notify_one();
    }

    // Only opening and explicit exports need this barrier. Stop joins below.
    void sync() {
        std::unique_lock<std::mutex> lock(mutex_);
        const size_t target=submitted_;
        urgent_=true;
        wake_.notify_one();
        drained_.wait(lock,[&]{return error() || completed_>=target;});
    }

    void close() {
        if(active()) {
            {
                std::lock_guard<std::mutex> lock(mutex_);
                stopping_=true;
            }
            wake_.notify_one();
            thread_.join();
        }
        for(auto& stream:streams_) if(stream.is_open()) {
            stream.close();
            if(!stream && !error()) error_="csv_close_failed";
        }
    }

private:
    struct Item { Channel channel; std::string data; size_t rows; };
    std::array<std::ofstream,count> streams_;
    std::array<std::atomic<size_t>,count> written_{};
    std::atomic<const char*> error_{nullptr};
    std::mutex mutex_;
    std::condition_variable wake_,drained_;
    std::thread thread_;
    std::deque<Item> pending_;
    size_t submitted_=0,completed_=0,buffered_=0;
    bool stopping_=false,urgent_=false;

    void run() noexcept {
        try {
            std::deque<Item> batch;
            for(;;) {
                {
                    std::unique_lock<std::mutex> lock(mutex_);
                    wake_.wait(lock,[&]{return stopping_ || !pending_.empty();});
                    if(pending_.empty()) return;
                    wake_.wait_for(lock,std::chrono::milliseconds(3),[&]{return stopping_ || urgent_;});
                    pending_.swap(batch);
                    urgent_=false;
                }
                std::array<bool,count> dirty{};
                std::array<size_t,count> rows{};
                size_t bytes=0;
                for(const auto& item:batch) {
                    streams_[item.channel]<<item.data;
                    dirty[item.channel]=true;
                    rows[item.channel]+=item.rows;
                    bytes+=item.data.size();
                }
                for(size_t i=0;i<count;++i) if(dirty[i]) {
                    streams_[i].flush();
                    if(!streams_[i]) throw std::runtime_error("csv_write_failed");
                    written_[i]+=rows[i];
                }
                {
                    std::lock_guard<std::mutex> lock(mutex_);
                    completed_+=batch.size();
                    buffered_-=bytes;
                }
                drained_.notify_all();
                batch.clear();
            }
        } catch(...) {
            {
                std::lock_guard<std::mutex> lock(mutex_);
                error_="csv_write_failed";
            }
            drained_.notify_all();
        }
    }
};
}
