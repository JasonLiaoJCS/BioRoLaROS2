#include "wiring_trial.hpp"
#include "r3_sweep.hpp"
#include <cassert>
#include <iostream>
using namespace rinbo_manual;
struct Motor {bool enable{},direction{}; double voltage{}; int state{};};
struct Packet { Motor l1,l2,l3,r1,r2,r3; int servo_control_mode{}; };
int main() {
    auto trial=WiringTrial::parse("R3","r3_sweep","-90");
    assert(!trial.servo() && trial.leg==5);
    for (auto name:names) {
        if (std::string(name)=="R3") continue;
        try { WiringTrial::parse(name,"r3_sweep","-90"); assert(false); }
        catch (const std::runtime_error&) {}
    }
    auto p=trial.plan();
    Packet c{};
    set_outputs(c,p,{}, {50,50,50,50,50,-500},p.max_pwm,true);
    assert(c.r3.enable && !c.r3.direction && c.r3.voltage==80);
    assert(!(c.l1.enable||c.l2.enable||c.l3.enable||c.r1.enable||c.r2.enable||c.servo_control_mode));
    R3Monitor g;
    auto prev=r3_sweep(0,13);
    for(int i=1;i<=17000;++i) {
        auto s=r3_sweep(i/1000.,13);
        assert(s.velocity[5] <= 0 && s.velocity[5] >= -9);
        assert(s.position[5] <= prev.position[5]+1e-10);
        assert(std::abs(s.velocity[5]-prev.velocity[5])<=.010);
        assert(std::abs((s.position[5]-prev.position[5])*1000-s.velocity[5])<.006);
        assert(!g.observe(13-s.position[5],.001));
        assert(s.done==(i==17000));
        prev=s;
    }
    assert(prev.position[5]==-77 && prev.velocity[5]==0);
    assert(g.observe(89.5,.001));
    assert(R3Monitor{}.observe(1,.010));
    assert(R3Monitor{}.observe(0,.031));
    assert(R3Monitor{}.observe(93,.001));
    assert(R3Monitor{}.observe(NAN,.001));
    std::cout << "passed profile, masks, PWM cap, reverse, speed, timing and travel guards\n";
}
