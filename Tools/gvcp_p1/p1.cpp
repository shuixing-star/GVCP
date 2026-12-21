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
#include <cstdio>
int main() {
    using namespace AP_HAL;
    GVCP v;
    v._enable.v=2; v._thr_min.v=0.8f; v._thr_max.v=4.8f;
    v._iq_max.v=10; v._rpm_max.v=1000;
    v.init();
    auto step=[&](int rpm,int mask=3,int fault=0,int delta=10,bool output=true){
        tick+=delta;
        const unsigned raw=32000+rpm;
        const uint8_t one[]={61,1,0,125,0,125,uint8_t(raw),uint8_t(raw>>8)};
        const uint8_t two[]={70,70,3,uint8_t(fault),uint8_t(fault>>8),uint8_t(fault>>16),0,uint8_t(tick/50)};
        if(mask&1) bus.rx.emplace_back(0x9801d0efU,one,8);
        if(mask&2) bus.rx.emplace_back(0x9802d0efU,two,8);
        v.update(true,output);
        return bus.last_da;
    };
    auto boot=[&](float value,int rpm=0,int fault=0,int dt=10){
        analog.v=value;
        assert(step(rpm,3,fault,dt,false)==0);
        assert(!v._ready && v._target_current==0);
        return v.can_arm();
    };
    for(float x:{-0.1f,NAN,INFINITY,0.8f,0.801f,0.85f,4.5f}){
        for(int i=0;i<50;i++)assert(!boot(x));
    }
    for(float x:{0.f,0.1f,0.5f,0.65f,0.79f,nextafterf(0.8f,0.0f)}){
        assert(!boot(0.8f));
        for(int i=0;i<30;i++)assert(!boot(x));
        assert(boot(x));assert(!boot(0.8f));
    }
    for(int i=0;i<50;i++)assert(!boot(0,11));
    for(int i=0;i<50;i++)assert(!boot(0,0,1));
    for(int i=0;i<31;i++)boot(0);
    assert(v.can_arm() && !v._throttle_valid);
    assert(!boot(0,0,0,51));
    for(int i=0;i<31;i++)boot(0);
    bus.fail_once=true;
    assert(!boot(0));
    for(int i=0;i<31;i++)boot(0);
    assert(v.can_arm());
    for(int i=0;i<50;i++)assert(step(0)==0 && !v._ready);
    analog.v=2.8f;
    for(int i=0;i<50;i++)assert(step(0)==0 && !v._ready);
    for(int i=0;i<31;i++)boot(0.79f);
    assert(v.can_arm());
    for(int i=0;i<30;i++)assert(step(0)==0 && !v._ready);
    assert(step(0)==0 && v._ready);
    analog.v=0.1f;assert(step(0)==0 && !v._ready);
    analog.v=2.8f;assert(step(0)==0 && !v._ready);
    v._thr_min.v=0;
    for(int i=0;i<50;i++)assert(!boot(0));
    v._thr_min.v=0.8f;
    puts("Strict 0.8V prearm boundary, restart, stale data, invalid input, K2, STOP failure, separate drive permission passed");
    auto start=[&](){
        analog.v=0.8f;
        for(int i=0;i<45;i++) assert(step(0)==0);
        analog.v=2.8f;
        assert(step(0)==50);
    };
    start();
    for(int i=1;i<=1000;i++) assert(step(500,i%5?0:3)==50);
    printf("10 seconds continuous: 1000 cycles, 2000 frames, 5.0 A each, 1 active node\n");
    assert(step(1000)==50);
    assert(step(-11)==0);
    start();
    for(int i=1;i<=20;i++) assert(step(500,1)==50);
    assert(step(500,1)==0);
    start(); assert(step(500,3,64)==0);
    start(); assert(step(500,3,0,51)==0);
    start(); bus.fail_once=true; assert(step(500)==0);
    start(); assert(step(500,3,0,10,false)==0);
    puts("Reverse motion, timeout, fault, scheduler delay, rear TX failure, output inhibit passed");
}
