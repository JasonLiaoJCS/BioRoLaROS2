// No FPGA, Core or ROS. A synthetic writer for the passive recorder test.
#include "src/capture.hpp"
#include <chrono>
#include <thread>
int main() {
    static rslip_trace::Tap tap;  // Match production. NI shell stacks can be only 512 KiB.
    tap.start();
    auto t=std::chrono::steady_clock::now();
    for(unsigned i=1;i<=4000;i++){
        t+=std::chrono::milliseconds(1);
        std::this_thread::sleep_until(t);
        rslip_trace::Frame f{};
        f.nonce=42;
        f.seq=i;
        f.start=f.acq=f.end=rslip_trace::now();
        f.enc[5]=-int(i);
        f.wall=rslip_trace::now(CLOCK_REALTIME);
        if(!tap.push(f)) return 1;
    }
}
