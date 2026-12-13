// Shared simulation/offline native PD adapter. No ROS, sockets or hardware I/O.
#include "motion_effort.hpp"
#include "control_velocity.hpp"
#include <array>
#include <algorithm>
#include <cmath>
#include <new>
#include <memory>

struct Target {
    rinbo_fsm::MotionEffort effort;
    std::array<double,6> target{}, previous{}, rad_per_count{};
    std::array<rinbo_fsm::ControlVelocity,6> filters{};
    double cap, tau;
    bool active=false;
};
extern "C" {
void* target_create(double kp,double kd,double ff,double friction,double fade,double cap,double tau,const double* rpc) {
    try {
        auto t = std::make_unique<Target>();
        t->effort={kp,kd,ff,friction,fade};
        t->effort.validate();
        if (!std::isfinite(cap) || cap<=0 || !std::isfinite(tau) || tau<0) {return nullptr;}
        for(int i=0;i<6;++i) {
            if(!std::isfinite(rpc[i]) || rpc[i]==0) {return nullptr;}
            t->rad_per_count[i]=rpc[i];
        }
        t->cap=cap;t->tau=tau;return t.release();
    } catch(...) {return nullptr;}
}
void target_destroy(void* ptr) {delete static_cast<Target*>(ptr);}
void target_reset(void* ptr,const double* counts) {
    auto& t=*static_cast<Target*>(ptr);
    for(int i=0;i<6;++i) {t.target[i]=counts[i];t.previous[i]=counts[i];t.filters[i].reset();}
    t.active=true;
}
// Caller supplies measured count feedback at low-level rate. Integrate velocity
// from measured Standing position, preserving multi-turn phase and zero offset.
// deadman/authority false: disable without residual, CPG or an extra slew tail.
int target_step(void* ptr,const double* counts,const double* velocity_rad_s,double dt,
                const int* enabled,int deadman,int authority,double* raw,double* pwm) {
    auto& t=*static_cast<Target*>(ptr);
    bool finite=std::isfinite(dt)&&dt>0&&dt<=.25;
    for(int i=0;i<6;++i) finite=finite&&std::isfinite(counts[i])&&std::isfinite(velocity_rad_s[i]);
    if(!finite||!deadman||!authority||!t.active) {
        for(int i=0;i<6;++i) {raw[i]=0;pwm[i]=0;t.filters[i].reset();}
        t.active=false;return finite?0:-1;
    }
    for(int i=0;i<6;++i) {
        if(!enabled[i]) {
            t.target[i]=counts[i];t.previous[i]=counts[i];t.filters[i].reset();raw[i]=pwm[i]=0;continue;
        }
        const double reference_velocity=velocity_rad_s[i]/t.rad_per_count[i];
        t.target[i]+=reference_velocity*dt;
        const double measured=t.filters[i].update((counts[i]-t.previous[i])/dt,dt,t.tau);
        t.previous[i]=counts[i];
        raw[i]=t.effort.command(t.target[i]-counts[i],reference_velocity,measured);
        if (!std::isfinite(reference_velocity) || !std::isfinite(t.target[i]) || !std::isfinite(raw[i])) {
            for(int j=0;j<6;++j) {raw[j]=pwm[j]=0;t.filters[j].reset();}
            t.active=false;return -1;
        }
        pwm[i]=std::clamp(raw[i],-t.cap,t.cap);
    }
    return 1;
}
}
