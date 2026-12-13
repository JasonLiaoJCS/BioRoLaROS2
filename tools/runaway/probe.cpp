// Standalone CPU-only trace producer. Does not link NI or ROS.
#include "capture.hpp"
#include "command_order.hpp"
#include "acquisition_clock.hpp"
#include "control_velocity.hpp"
#include "checkpoint.hpp"
#include <cassert>
#include <iostream>
#include <fstream>
#include <algorithm>
#include <array>
#include <vector>
#include <cmath>
using namespace rslip_trace;
void faults() {
    Order o;
    assert(!o.accept("1:2:3:4",1,8,false));
    assert(o.accept("1:2:3:4",1,8,true));
    assert(o.accept("1:2:3:5",1,9,false));
    assert(!o.accept("1:2:3:5",1,9,false) && o.duplicate==1);
    assert(!o.accept("1:2:3:4",1,8,false) && o.out_of_order==1);
    assert(o.accept("1:2:3:7",1,11,false) && o.skipped==1);
    assert(!o.accept("1:2:3:8",2,12,false));
    assert(!o.accept("1:3:0:0",1,1,false));
    assert(o.accept("1:3:0:0",1,1,true));
    assert(!o.accept("1:2:3:7",1,11,false));
    assert(o.accept("1:3:0:1",1,2,false));
    assert(o.accept("1:3:1:0",1,3,true));
    assert(!o.accept("1:3:0:3",1,4,false));
    assert(!o.accept("1:3:1:3oops",1,4,false));
    rinbo_fsm::AcquisitionClock c;
    double dt;
    assert(c.advance("",.25,dt) && !dt);
    assert(c.advance("acq:7:1000000",.25,dt));
    assert(!c.advance("acq:7:1000000",.25,dt));
    assert(!c.advance("acq:7:900000",.25,dt));
    assert(!c.advance("acq:8:2000000",.25,dt));
    assert(!c.advance("",.25,dt));
    assert(!c.advance("acq:7:501000000",.25,dt));
    assert(c.advance("acq:7:6000000",.25,dt) && std::abs(dt-.005)<1e-10);
    assert(c.advance("acq:7:7000000",.25,dt));
    rinbo_fsm::ControlVelocity old,updated;
    old.update(42000,.001,.005); updated.update(42000,.001,.005);
    auto before=old.update(42/.000236,.000236,.005);
    auto after=updated.update(42/dt,dt,.005);
    assert(std::abs(after-42000)<.01);
    std::cout<<"burst filtered "<<before<<" -> "<<after<<" delta PWM "<<.003*(before-after)<<"\n";
    Tap full;
    for(int i=0;i<1023;i++) assert(full.push(Frame{}));
    assert(!full.push(Frame{}));
}
int main(int argc,char** argv) {
    faults();
    if(argc!=4) return 0;
    int count=std::stoi(argv[1]), mode=std::stoi(argv[2]);
    std::string root=argv[3];
    static Tap tap;
    recorder::Checkpoint checkpoint;
    std::vector<std::ofstream> files;
    std::string record(235,'0');
    if(mode>=0) {
        for(auto name:{"metadata.yaml","events.csv","commands.csv","controller_samples.csv",
                       "power_samples.csv","summary.csv","motor_samples.csv","transport.csv"})
            files.emplace_back(root+"/"+name);
        if(mode) checkpoint.start(root,mode);
    } else if(mode==-1) tap.start();
    Frame f{};
    f.nonce=123; f.valid_motor=1;
    std::vector<int64_t> late;
    std::vector<int64_t> wake; wake.reserve(count);
    std::thread timer([&]{
        auto begin=now();
        for(int i=1;i<=count;++i){
            auto next=begin+i*1000000ULL;
            timespec t{long(next/1000000000),long(next%1000000000)};
            clock_nanosleep(CLOCK_MONOTONIC,TIMER_ABSTIME,&t,nullptr);
            wake.push_back(now()-next);
        }
    });
    late.reserve(count);
    uint64_t base=now(),busy=now(CLOCK_PROCESS_CPUTIME_ID),max_push=0;
    for(int i=1;i<=count;i++) {
        uint64_t deadline=base+i*1000000ULL;
        timespec ts{long(deadline/1000000000),long(deadline%1000000000)};
        clock_nanosleep(CLOCK_MONOTONIC,TIMER_ABSTIME,&ts,nullptr);
        f.start=now(); f.acq=f.start; f.wall=now(CLOCK_REALTIME); f.seq=i;
        late.push_back(f.start-deadline);
        f.enc[5]=-i; f.enc[2]=i;
        f.end=now();
        if(mode==-1) { tap.push(f); max_push=std::max(max_push,now()-f.end); }
        if(mode>=0) for(int j=2;j<7;j++) files[j]<<i<<","<<record<<std::endl;
    }
    timer.join();
    std::sort(wake.begin(),wake.end());
    std::cout<<"separate timer p99/max us "<<wake[count*99/100]/1e3<<" "<<wake.back()/1e3<<" ";
    for(auto& stream:files) stream.close();
    checkpoint.finish(true);
    assert(!checkpoint.error());
    double cpu=(now(CLOCK_PROCESS_CPUTIME_ID)-busy)*100.0/(now()-base);
    std::sort(late.begin(),late.end());
    std::cout<<"mode "<<mode<<" n "<<count<<" cpu% "<<cpu<<" p99/worst wake us "
             <<late[count*99/100]/1e3<<" "<<late.back()/1e3<<" push max us "<<max_push/1e3<<"\n";
}
