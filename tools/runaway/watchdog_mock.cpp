#include <cassert>
#include <cmath>
#include <random>
#include <functional>
#include <mutex>
#include <vector>
#include "sensor_window.hpp"
#include "command_watchdog.hpp"
#include "capture.hpp"
#include "direction_gate.hpp"
static uint64_t tick=1000000000;
namespace rslip_trace {
uint64_t fakeNow(int=0){return tick;}
struct FakeTap {void push(const Frame&){}};
}
namespace core {
uint64_t dispatch_count=0, dispatch_rx_ns=0;
void spinOnce(){}
template<class T> struct Subscriber {};
template<class T> struct Publisher {T last; void publish(T data){ last=data; }};
}
struct Header {
    std::string id;
    unsigned n=0;
    void set_frameid(std::string v){id=v;}
    std::string frameid()const{return id;}
    unsigned seq()const{return n;}
    Header stamp()const{return *this;}
    int sec()const{return 1;}
    int usec()const{return 0;}
};
namespace motor_msg {
struct LegCmd {
    bool on=false;
    bool enable()const{return on;}
    bool dir=true;
    int size=300;
    bool direction()const{return dir;}
    bool reset=false;
    bool reset_position()const{return reset;}
    int voltage()const{return on?size:0;}
};
struct ServoCmd {int position_encoder()const{return 2000;}};
struct MotorCmdStamped {
    Header h;
    LegCmd leg;
    ServoCmd servo;
    int mode=0;
    bool has_header()const{return true;}
    const Header& header()const{return h;}
    int servo_control_mode()const{return mode;}
#define LEG(x) bool has_##x()const{return true;} bool has_s##x()const{return true;} \
    const LegCmd& x()const{return leg;} const ServoCmd& s##x()const{return servo;}
    LEG(l1) LEG(l2) LEG(l3) LEG(r1) LEG(r2) LEG(r3)
};
struct MotorStateStamped {
    Header h;
    Header* mutable_header(){return &h;}
    void set_servo_control_mode(int){}
};
}
namespace power_msg {
struct PowerCmdStamped {
    bool on=true;
    bool digital()const{return on;}
    bool signal()const{return on;}
    bool power()const{return on;}
};
struct PowerStateStamped {};
}
struct MockIO {
    int last_op=0,status_=0,cm=0,active_writes=0;
    int fail_at=0,writes=0,active_after_error=0;
    bool ok(bool active) {
        last_op=++writes==fail_at ? -77 : 0;
        if (last_op<0) status_=last_op;
        else if (status_<0 && active) ++active_after_error;
        return last_op>=0;
    }
    bool enabled[6]={},reset[6]={};
    int pwm[6]={};
    void write_en_(int i,bool v){if(!ok(v))return; enabled[i]=v; active_writes+=v;}
    void write_iv_(int i,int v){if(!ok(v!=0))return; pwm[i]=v; active_writes+=v!=0;}
    void write_rp_(int i,bool v){if(!ok(v))return; reset[i]=v;}
    void write_cm_(int v){if(!ok(v!=0))return; cm=v;active_writes+=v!=0;}
    int r_dir_[6]={0,1,2,3,4,5},r_iv_[6]={0,1,2,3,4,5},read_error=0;
    MockIO* fpga_session_=this;
    bool dir[6]={};
    uint64_t moved[6]={},narrowest=UINT64_MAX;
    unsigned moves=0;
    void write_dir_(int i,bool v){
        if(!ok(true))return;
        if (dir[i]!=v) {
            assert(!pwm[i]); // magnitude is already gone when DIR moves
            if (moved[i]) narrowest=std::min(narrowest,tick-moved[i]);
            moved[i]=tick;
            ++moves;
        }
        dir[i]=v;
    }
    void write_state_(int,bool){if(!ok(true))return; }
    void write_position_bus_(int,int){if(!ok(true))return; }
};
std::function<void()> on_read;
struct FpgaHandler {
    MockIO moduleIO;
    int status_=0,power_read=0,w_pb_digital_=0,w_pb_signal_=1,w_pb_power_=2;
    int powerboard_V_list_[8]={},powerboard_I_list_[8]={},raw_adc[16]={};
    std::vector<bool> session_;
    void write_powerboard_(std::vector<bool>* p){session_=*p;}
    void read_powerboard_data_(){if(on_read)on_read();}
};
using NiFpga_Bool=bool;
constexpr bool NiFpga_False=false,NiFpga_True=true;
void NiFpga_MergeStatus(int* p,int s){*p|=s;}
int NiFpga_ReadBool(std::vector<bool>& regs,int i,bool* value){*value=regs.at(i);return 0;}
int NiFpga_ReadBool(MockIO* io,int i,bool* value){*value=io->dir[i];return io->read_error;}
int NiFpga_ReadU16(MockIO* io,int i,uint16_t* value){*value=io->pwm[i];return 0;}
struct Rinbo {
    std::mutex main_mtx_;
    FpgaHandler fpga_;
    struct Console{void deviceUpdated(){}} console_;
    std::vector<bool> powerboard_state_{true,true,true};
    int servo_control_mode_=0;
    void powerboardPack(power_msg::PowerStateStamped&){}
    void motorPack(motor_msg::MotorStateStamped&);
    void processMotorCommands();
    void mainLoop_(core::Subscriber<power_msg::PowerCmdStamped>&,core::Publisher<power_msg::PowerStateStamped>&,
                   core::Subscriber<motor_msg::MotorCmdStamped>&,core::Publisher<motor_msg::MotorStateStamped>&);
};
#define now fakeNow
#define Tap FakeTap
#include "driver.inc"
#undef Tap
#undef now
void Rinbo::motorPack(motor_msg::MotorStateStamped&){sample.acq=tick;}

int main(){
    Rinbo driver;
    core::Subscriber<power_msg::PowerCmdStamped> ps;
    core::Subscriber<motor_msg::MotorCmdStamped> ms;
    core::Publisher<power_msg::PowerStateStamped> pp;
    core::Publisher<motor_msg::MotorStateStamped> mp;
    auto loop=[&]{driver.mainLoop_(ps,pp,ms,mp);};
    auto& io=driver.fpga_.moduleIO;
    auto& w=rslip_trace::watchdog();
    sample.nonce=12345;
    uint32_t n=0;
    auto send=[&](bool enabled,int mode,uint64_t age=0,bool replay=false){
        motor_msg::MotorCmdStamped m;
        m.leg.on=enabled;m.mode=mode;
        m.h.id=std::to_string(sample.nonce ^ sensors.epoch)+":1:1:42:"+std::to_string(tick-age);
        m.h.n=replay?n:++n;
        ++core::dispatch_count; core::dispatch_rx_ns=tick;
        motor_data_cb(m);
    };
    auto setup=[&]{
        w={}; sensors={}; order={}; on_read={}; // new simulated process
        driver.powerboard_state_={true,true,true};
        for(int i=0;i<3;i++){tick+=1000000;loop();}
        tick+=1000000;send(false,0);loop();
        assert(sensors.armed && !w.trip);
    };
    auto locked=[&](int cause){
        assert(int(w.trip)==cause && int(sample.updated)==cause);
        assert(!sample.valid_motor && !driver.fpga_.session_[2] && io.cm==0);
        for(int i=0;i<6;i++)assert(!io.enabled[i]&&!io.pwm[i]&&!io.reset[i]);
        assert(mp.last.h.id.substr(0,4)==(cause==3?"wd3:":"wd4:"));
    };
    setup();tick+=1000000000;loop();assert(!w.trip); // no output
    send(true,2);loop();assert(io.cm==2 && io.pwm[5]==300);
    assert(sample.fast.dir_write[5]==tick && sample.fast.pwm_write[5]==tick);
    assert(sample.fast.read[5]==tick && sample.fast.dir[5] && sample.fast.input[5]==300);
    {
        auto copy=sample;
        rslip_trace::Directions diag{};
        diag.observe(copy);
        copy.acq+=1000000;
        copy.direction[5]=copy.fast.dir[5]=0;
        copy.pwm[5]=100;
        diag.observe(copy);
        assert(diag.live_changes[5]==1 && diag.before[5]==300 && diag.after[5]==100);
        assert(diag.input_misses[5]==1 && diag.misses[5]==0);
        copy.acq+=11000000;
        copy.direction[5]=1;
        copy.fast.status[5]=-1;
        diag.observe(copy);
        assert(diag.live_changes[5]==1 && diag.input_misses[5]==1 && diag.errors[5]==1);
    }
    io.dir[5]=false;loop();
    assert(!sample.fast.dir_write[5] && rslip_trace::directions().misses[5]==1 && !w.trip);
    io.read_error=-1;loop();
    assert(sample.fast.status[5]<0 && rslip_trace::directions().errors[5]==1);
    assert(!w.trip && io.enabled[5] && io.pwm[5]==300 && !io.status_);
    io.read_error=0;
    tick+=99999999;send(true,2,0,true);loop();assert(!w.trip && order.duplicate==1);
    int before=io.active_writes;
    tick++;on_read=[&]{send(true,2);};loop();locked(3);
    assert(io.active_writes==before); // callback during reads cannot reactivate
    on_read={};
    for(int i=0;i<1000;i++){
        tick+=1000000;power_data_cb({true});send(i%2,2*(i%2));loop();locked(3);
    }
    power_data_cb({false});loop();locked(3);
    assert(!driver.fpga_.session_[0]&&!driver.fpga_.session_[1]);
    setup();send(false,2);loop();assert(io.cm==2);
    tick+=100000000;loop();locked(3); // ABAD only
    setup();send(true,0,100000000);loop();locked(4);
    setup();send(true,0);loop();tick+=1000000;send(false,0);loop();
    tick+=200000000;loop();assert(!w.trip && !io.enabled[0]);
    send(true,0);loop();tick+=99000000;
    on_read=[&]{tick+=2000000;send(true,2);};loop();locked(3);
    setup();send(true,0,50000000);tick+=50000000;loop();locked(4);
    // Inject a single NI write failure at each command register. A failed
    // direction write must never be followed by a new nonzero amplitude.
    for (int index=1;index<=6*6+6+1;++index) {
        io.status_=io.last_op=io.fail_at=io.active_after_error=0;
        setup();
        tick+=10000000;send(true,2);loop();assert(io.enabled[5] && io.pwm[5]==300);
        io.writes=0;io.fail_at=index;
        tick+=1000000;send(true,2);motor_cmd_data.leg.reset=true;loop();
        assert(io.status_==-77 && io.active_after_error==0);
        assert(sample.updated==2 && !sample.write && !sample.valid_motor);
        assert(!sensors.epoch && !sensors.armed && !motor_message_updated);
        assert(!io.cm && !driver.servo_control_mode_);
        int leg=index<=36 ? (index-1)/6 : index<=42 ? index-37 : 0;
        assert(sample.write_status[leg]==-77);
        for(int i=0;i<6;++i)assert(!io.enabled[i]&&!io.pwm[i]&&!io.reset[i]);
        tick+=1000000;send(true,2);loop();
        assert(!sample.valid_motor && !io.active_after_error && !io.cm);
    }
    puts("43 injected write failures passed: no remaining active writes, disable all, discard pending, preserve error.");
    // The gate as the Driver applies it, on all six legs.
    io.status_=io.last_op=io.fail_at=0;
    auto drive=[&](bool dir,int size,uint64_t step=1240000){
        tick+=step;
        motor_msg::MotorCmdStamped m;
        m.leg.on=true;m.leg.dir=dir;m.leg.size=size;m.mode=2;
        m.h.id=std::to_string(sample.nonce ^ sensors.epoch)+":1:1:42:"+std::to_string(tick);
        m.h.n=++n;
        ++core::dispatch_count; core::dispatch_rx_ns=tick;
        motor_data_cb(m);loop();
        for(int i=0;i<6;i++) {
            assert(io.enabled[i] && sample.direction[i]==io.dir[i] && sample.pwm[i]==io.pwm[i]);
            assert(sample.requested[i]==size && (io.pwm[i]==size || !io.pwm[i]));
            assert(!io.pwm[i] || io.dir[i]==dir);                       // never drive the wrong way
            assert(!io.pwm[i] || tick-io.moved[i]>=8000000);            // nor before DIR has settled
        }
    };
    for (uint64_t pulse:{1240000ULL,1850000ULL,3200000ULL,3700000ULL,7900000ULL}) {
        setup();
        for(int i=0;i<20;i++) drive(true,40);
        assert(io.pwm[4]==40);
        const unsigned moves=io.moves;
        drive(false,6);assert(!io.pwm[4]);
        drive(false,6,pulse);assert(!io.pwm[4]);
        drive(true,46);assert(io.pwm[4]==46);   // resumes at once, DIR never moved
        assert(io.moves==moves && io.dir[4]);
    }
    setup();
    for(int i=0;i<20;i++) drive(true,100);
    const auto live=rslip_trace::directions().live_changes[4];
    uint64_t begin=tick+1240000;
    int held=0;
    do { drive(false,90); ++held; } while(!io.pwm[4]);
    assert(tick-begin>=16000000 && tick-begin<20000000 && !io.dir[4]); // real braking still arrives
    assert(rslip_trace::directions().live_changes[4]==live+1);
    assert(rslip_trace::directions().before[4]==100 && rslip_trace::directions().after[4]==90);
    drive(false,0);assert(!io.pwm[4] && !io.dir[4]);
    // Power loss: the level is unproven again, so the next drive must settle.
    driver.powerboard_state_[2]=false;tick+=1000000;loop();
    setup();drive(false,50);assert(!io.pwm[4]);
    std::mt19937 random(20261222);
    setup();
    io.narrowest=UINT64_MAX;
    unsigned before_moves=io.moves;
    bool dir=true;
    for(int i=0;i<400000;i++) {
        if (random()%(i%3?4:40)==0) dir=!dir;
        drive(dir,random()%5?int(random()%3301):0,1000000+random()%3000000);
    }
    assert(io.moves-before_moves>1000 && io.narrowest>=8000000);
    printf("Direction gate passed: 5 short pulses hidden, %d frames to a real change, %u random moves, narrowest %.2f ms.\n",
           held,io.moves-before_moves,io.narrowest/1e6);
    puts("Driver loop passed: idle, normal stop, 100 ms boundary, duplicate, stale echo, ABAD, delayed callback, power cycle and reconnect lock.");
}
