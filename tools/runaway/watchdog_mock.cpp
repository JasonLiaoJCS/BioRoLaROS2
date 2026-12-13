#include <cassert>
#include <cmath>
#include <functional>
#include <mutex>
#include <vector>
#include "sensor_window.hpp"
#include "command_watchdog.hpp"
#include "capture.hpp"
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
    bool direction()const{return true;}
    bool reset_position()const{return false;}
    int voltage()const{return on?300:0;}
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
    bool enabled[6]={},reset[6]={};
    int pwm[6]={};
    void write_en_(int i,bool v){enabled[i]=v; active_writes+=v;}
    void write_iv_(int i,int v){pwm[i]=v; active_writes+=v!=0;}
    void write_rp_(int i,bool v){reset[i]=v;}
    void write_cm_(int v){cm=v;active_writes+=v!=0;}
    int r_dir_[6]={0,1,2,3,4,5},r_iv_[6]={0,1,2,3,4,5},read_error=0;
    MockIO* fpga_session_=this;
    bool dir[6]={};
    void write_dir_(int i,bool v){dir[i]=v;}
    void write_state_(int,bool){}
    void write_position_bus_(int,int){}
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
    puts("Driver loop passed: idle, normal stop, 100 ms boundary, duplicate, stale echo, ABAD, delayed callback, power cycle and reconnect lock.");
}
