#pragma once
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <filesystem>
#include <mutex>
#include <thread>
#include <string>
#include <fcntl.h>
#include <unistd.h>

namespace recorder {
// The streams belong to the ROS executor. This worker only uses independent
// descriptors. The offset is a lower bound on synced bytes, not a row boundary.
class Checkpoint {
    std::mutex lock;
    std::condition_variable wake;
    bool done=false, clean=false;
    std::thread worker;
    std::filesystem::path dir;
    std::atomic<bool> failed{false};
    static bool sync(const std::filesystem::path& path,bool directory,off_t& end) {
        int fd=open(path.c_str(),(directory?O_DIRECTORY|O_RDONLY:O_RDWR)|O_CLOEXEC|O_NOFOLLOW);
        if(fd<0) return false;
        if(!directory) end=lseek(fd,0,SEEK_END);
        bool ok=end>=0 && (directory?fsync(fd):fdatasync(fd))==0;
        return close(fd)==0 && ok;
    }
    bool save(bool final) {
        off_t bytes=0;
        if(!sync(dir.parent_path().empty()?".":dir.parent_path(),true,bytes)) return false;
        std::string text=final?"closed\n":"open\n";
        for(auto name:{"metadata.yaml","events.csv","commands.csv","controller_samples.csv",
                       "power_samples.csv","summary.csv","motor_samples.csv","transport.csv"}) {
            if(!sync(dir/name,false,bytes)) return false;
            text+=std::string(name)+" "+std::to_string(bytes)+"\n";
        }
        auto tmp=dir/"checkpoint.tmp";
        int fd=open(tmp.c_str(),O_CREAT|O_WRONLY|O_TRUNC|O_NOFOLLOW|O_CLOEXEC,0600);
        if(fd<0) return false;
        bool ok=write(fd,text.data(),text.size())==ssize_t(text.size()) && fsync(fd)==0;
        return close(fd)==0 && ok && rename(tmp.c_str(),(dir/"checkpoint").c_str())==0 &&
            sync(dir,true,bytes);
    }
public:
    ~Checkpoint() { finish(false); }
    bool error() const { return failed.load(); }
    void start(std::filesystem::path path,int interval_ms=250) {
        finish(false);
        dir=std::move(path);
        done=clean=false;
        failed=false;
        worker=std::thread([this,interval_ms] {
            try {
                std::unique_lock<std::mutex> guard(lock);
                for(;;) {
                    bool last=done, final=last && clean;
                    guard.unlock();
                    if(!save(final)) { failed=true; return; }
                    if(last) return;
                    guard.lock();
                    wake.wait_for(guard,std::chrono::milliseconds(interval_ms),[this]{return done;});
                }
            } catch(...) { failed=true; }
        });
    }
    void finish(bool success) {
        if(!worker.joinable()) return;
        { std::lock_guard<std::mutex> guard(lock); done=true; clean=success; }
        wake.notify_one();
        worker.join();
    }
};
}
