// Host test only. One translation unit lets the harness inspect the preview state.
#include <cstdint>
#include <cassert>
#include <cmath>
#include <cstring>
#include <deque>
#include <map>
#include <string>
#include <algorithm>
using std::isfinite;
#define HAL_CANMANAGER_ENABLED 1
#define HAL_MAX_CAN_PROTOCOL_DRIVERS 2
#define HAL_GVCP_THR_PIN 2
#define HAL_GVCP_FWD_PIN 56
#define HAL_GVCP_REV_PIN 57
#define HAL_GPIO_INPUT 0
#define AP_GROUPINFO(...) 0
#define AP_GROUPEND 0
#define GCS_SEND_TEXT(...) ((void)0)
namespace AP_Param { using GroupInfo=int; void setup_object_defaults(void*,const int*){} }
template <typename T> struct Param {
    T v{};
    operator T() const { return v; }
    T get() const { return v; }
};
using AP_Int8=Param<int8_t>;
using AP_Int16=Param<int16_t>;
using AP_Float=Param<float>;
float constrain_float(float f,float lo,float hi){return std::max(lo,std::min(f,hi));}
bool is_zero(float f){return f==0;}
static uint32_t tick;
namespace AP_HAL {
uint32_t millis(){return tick;}
uint64_t micros64(){return uint64_t(tick)*1000;}
struct AnalogSource {
    float v=0.5f;
    float voltage_average(){return v;}
    bool override_latest=false;
    float latest=0;
    float voltage_latest(){return override_latest ? latest : v;}
    AnalogSource *channel(int){return this;}
} analog;
struct GPIO {
    bool f=true,r=false;
    bool valid_pin(int){return true;}
    bool read(int p){return p==56?f:r;}
    void pinMode(int,int){}
    void write(int,int){}
} pins;
struct HAL { AnalogSource *analogin=&analog; GPIO *gpio=&pins; };
struct CANFrame {
    static constexpr uint32_t FlagEFF=0x80000000U, MaskExtID=0x1FFFFFFFU;
    uint32_t id{};
    uint8_t data[8]{}, dlc{};
    CANFrame()=default;
    CANFrame(uint32_t i,const uint8_t *d,uint8_t n):id(i),dlc(n){memcpy(data,d,n);}
    bool isExtended() const{return id&FlagEFF;}
    bool isRemoteTransmissionRequest() const{return false;}
    bool isErrorFrame() const{return false;}
    bool isCanFDFrame() const{return false;}
};
struct CANIface {
    enum CanIOFlags { AbortOnError };
    std::deque<CANFrame> rx;
    bool off=false,full=false;
    int last_da=0;
    bool fail_once=false;
    unsigned queries=0;
    unsigned sent=0, polls=0;
    bool is_initialized(){return true;}
    bool is_busoff(){return off;}
    bool select(bool &rd,bool &wr,const CANFrame *p,uint64_t until){
        assert(rd && !wr && !p && until==micros64()); ++polls; return !rx.empty();
    }
    int receive(CANFrame &f,uint64_t &t,CanIOFlags&){
        if(rx.empty()) return 0;
        f=rx.front(); rx.pop_front(); t=micros64(); return 1;
    }
    int send(const CANFrame &f,uint64_t,CanIOFlags){

        assert(f.dlc==8 && f.id==(sent%2?0x8c01f0d0U:0x8c01efd0U));
        assert(f.data[7]==uint8_t(sent/2));
        int iq=int(f.data[0])+256*int(f.data[1])-32000;
        assert(f.data[2]==0 && f.data[3]==125 && f.data[4]==(iq?1:0));
        assert(!f.data[5] && !f.data[6]);
        if(sent%2) assert(iq==last_da);
        last_da=iq;
        ++sent;
        if(fail_once && !(sent%2)) {fail_once=false;return 0;}
        return 1;
    }
} bus;
}
const AP_HAL::HAL &hal=AP_HAL::HAL{};
struct AP_CANDriver {
    virtual void init(uint8_t,bool)=0;
    virtual bool add_interface(AP_HAL::CANIface*)=0;
};
namespace AP_CAN {enum class Protocol{MX_CAN};}
struct AP_CANManager {
    static AP_CANManager *get_singleton(){static AP_CANManager m;return &m;}
    AP_CANDriver *get_driver(uint8_t) const {return nullptr;}
    bool register_driver(AP_CAN::Protocol, AP_CANDriver *d){return d->add_interface(&AP_HAL::bus);}
};
struct GCS {
    std::map<std::string,float> values;
    void send_named_float(const char *k,float v){assert(strlen(k)<=10);values[k]=v;}
};
GCS &gcs(){static GCS g;return g;}
#define private public
#include "Rover/GVCP.h"
#undef private
#include "libraries/AP_MX_CAN/AP_MX_CAN.cpp"
#include "Rover/GVCP.cpp"
#include "mock_arming.h"
#include <cstdio>
int main(int argc,char**) {
    using namespace AP_HAL;
    GVCP &v=rover.g2.gvcp;
    v._enable.v=2; v._thr_min.v=0.5f; v._thr_max.v=4.29f;
    v._iq_max.v=10; v._rpm_max.v=1000;
    v._iq_rise.v=40; v._iq_start.v=0;
    v.init();
    // Run once per missing address. Each bit represents one CAN status frame.
    const int single = argc==1 ? 3 : 12;
    auto step=[&](int mask=15,bool output=false,int fault=0,int rpm=0){
        tick+=10;
        for(int i=0;i<2;i++){
            const unsigned raw=32000+(i ? rpm : 0);
            const uint8_t one[]={61,1,0,125,0,125,uint8_t(raw),uint8_t(raw>>8)};
            const uint8_t two[]={70,70,3,uint8_t((fault>>i)&1),0,0,0,uint8_t(tick/50)};
            if(mask&(1<<(2*i))) bus.rx.emplace_back(0x9801d0efU+i,one,8);
            if(mask&(2<<(2*i))) bus.rx.emplace_back(0x9802d0efU+i,two,8);
        }
        v.update(true,output);
        return bus.last_da;
    };
    analog.v=.49f;
    for(int mask:{0,single,single|(single==3?4:1)}){
        for(int i=0;i<60;i++)assert(step(mask)==0 && !v.can_arm());
    }
    for(int f:{1,2})for(int i=0;i<50;i++)assert(step(15,false,f)==0 && !v.can_arm());
    for(int i=0;i<50;i++)assert(step(15,false,0,11)==0 && !v.can_arm());
    for(int i=0;i<30;i++)assert(step()==0 && !v.can_arm());
    assert(step()==0 && v.can_arm());
    auto zero=[&](){
        analog.v=.5f;
        for(int i=0;i<30;i++)assert(step(15,true)==0 && !v._ready);
        assert(step(15,true)==0 && v._ready);
    };
    auto ramp_to=[&](float goal){
        const float from=analog.v;
        for(int i=1;i<=20;i++){
            analog.v=i==20?goal:from+(goal-from)*float(i)/20.f;
            step(15,true);
            assert(!v.pedal_trip());
        }
    };
    zero();
    ramp_to(.5f+.30f*(4.29f-.5f));
    for(int i=0;i<40;i++)step(15,true);
    assert(step(15,true)==30);
    ramp_to(4.29f);
    for(int i=0;i<50;i++)step(15,true);
    assert(step(15,true)==100);
    analog.v=4.29f; assert(step(15,true)==100);
    for(int i=0;i<20;i++)assert(step(single,true)==100);
    assert(step(single,true)==0 && !v._ready);
    for(int i=0;i<60;i++)assert(step(15,true)==0 && !v._ready);
    zero();
    ramp_to(4.29f); for(int i=0;i<60;i++)step(15,true);
    assert(bus.last_da==100);
    assert(step(15,true,2)==0 && !v._ready);
    AP_Arming_Rover a;
    auto cycle=[&](int mask=15,int fault=0) {
        step(mask,a.armed,fault);
        a.gvcp_monitor();
        if (tick%1000==0) a.gvcp_startup();
    };
    analog.v=.49f;
    for(int i=0;i<210;i++)cycle();
    assert(a.armed);
    for(int i=0;i<20;i++)cycle(single);
    assert(a.armed);
    cycle(single);
    assert(!a.armed && !v._ready && bus.last_da==0);
    assert(strstr(v.controller_error(),single==3?"240":"239"));
    analog.v=.5f; // equality fails the strict prearm check
    for(int i=0;i<210;i++)cycle();
    assert(!a.armed);
    analog.v=.49f;
    a.permit=false;
    for(int i=0;i<210;i++)cycle();
    assert(!a.armed);
    a.permit=true;
    for(int i=0;i<110;i++)cycle();
    assert(a.armed);
    cycle(15,single==3?1:2);
    assert(!a.armed && !v._ready && bus.last_da==0);
    a.gvcp_cancel_restart();
    for(int i=0;i<350;i++)cycle();
    assert(!a.armed && v.can_arm());
    assert(a.arm(AP_Arming_Rover::Method::MAVLINK,true));
    for(int i=0;i<40;i++)cycle();
    assert(v._ready);
    analog.v=4.17f;cycle();
    assert(!a.armed && !v._ready && v.pedal_trip() && bus.last_da==0);
    analog.v=0;for(int i=0;i<200;i++)cycle();
    assert(!a.armed && !v.can_arm());
    analog.v=.49f;
    for(int i=0;i<300;i++)cycle();
    assert(!a.armed && v.can_arm() && v.pedal_trip());
    assert(!a.arm(AP_Arming_Rover::Method::GVCP_LOCAL,true));
    a.permit=false;
    assert(!a.arm(AP_Arming_Rover::Method::MAVLINK,true) && v.pedal_trip());
    a.permit=true;
    assert(a.arm(AP_Arming_Rover::Method::MAVLINK,true) && !v.pedal_trip());
    for(int i=0;i<40;i++)cycle();
    assert(v._ready);
    puts("PASS pedal jump disarm, no auto retry, zero checks and deliberate MAVLink rearm");
    puts("PASS loss, fault, full prearm retry and manual cancellation");
}
