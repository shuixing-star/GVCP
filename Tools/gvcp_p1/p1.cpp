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
#include <cstdio>
int main() {
    using namespace AP_HAL;
    GVCP v;
    v._enable.v=2; v._thr_min.v=0.8f; v._thr_max.v=4.8f;
    v._iq_max.v=10; v._rpm_max.v=1000;
    v._iq_rise.v=40; v._iq_start.v=0;
    v.init();
    auto step=[&](int rpm,int mask=3,int fault=0,int delta=10,bool output=true){
        tick+=delta;
        const unsigned raw=32000+rpm;
        const uint8_t one[]={61,1,0,125,0,125,uint8_t(raw),uint8_t(raw>>8)};
        const uint8_t two[]={70,70,3,uint8_t(fault),uint8_t(fault>>8),uint8_t(fault>>16),0,uint8_t(tick/50)};
        if(mask&1) bus.rx.emplace_back(0x9801d0efU,one,8);
        if(mask&2) bus.rx.emplace_back(0x9802d0efU,two,8);
        bus.rx.emplace_back(0x9801d0f0U,one,8);
        bus.rx.emplace_back(0x9802d0f0U,two,8);
        v.update(true,output);
        return bus.last_da;
    };
    auto boot=[&](float value,int rpm=0,int fault=0,int dt=10){
        analog.v=value;
        assert(step(rpm,3,fault,dt,false)==0);
        assert(!v._ready && v._target_current==0);
        return v.can_arm();
    };
    for(float x:{-0.1f,NAN,INFINITY,0.8f,0.801f,0.85f,4.3f}){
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
    auto ramp_to=[&](float goal, int rpm=0) {
        const float from=analog.v;
        for(int i=1;i<=20;i++){
            analog.v=i==20 ? goal : from+(goal-from)*float(i)/20.f;
            step(rpm);
            assert(!v.pedal_trip());
        }
    };
    auto start=[&](){
        analog.v=0.8f;
        for(int i=0;i<45;i++) assert(step(0)==0);
        ramp_to(2.8f);
        for(int i=0;i<50;i++)step(0);
        assert(bus.last_da==50);
    };
    start();
    for(int i=1;i<=1000;i++) assert(step(500,i%5?0:3)==50);
    printf("10 seconds continuous: 1000 cycles, 2000 frames, 5.0 A each, 2 active nodes\n");
    assert(step(1000)==50);
    assert(step(-11)==0);
    start();
    for(int i=1;i<=20;i++) assert(step(500,1)==50);
    assert(step(500,1)==0);
    start(); assert(step(500,3,64)==0);
    start(); assert(step(500,3,0,51)==0);
    start(); bus.fail_once=true; assert(step(500)==0);
    start(); assert(step(500,3,0,10,false)==0);
    v._thr_min.v=.9f; v._thr_max.v=4.2f; v._iq_max.v=400;
    for(int i=0;i<40;i++)assert(!boot(.9f));
    for(int i=0;i<31;i++)boot(.83f);
    assert(v.can_arm());
    auto ready=[&](){
        analog.override_latest=false;
        analog.v=.83f;
        for(int i=0;i<40;i++)assert(step(0)==0);
        assert(v._ready);
    };
    const float above = nextafterf(4.3f, INFINITY);
    analog.override_latest=true;analog.latest=above;
    for(int i=0;i<40;i++)assert(!boot(.83f));
    assert(v._pedal_high);
    for(float bad:{.1f,above,4.301f,5.f,NAN,INFINITY}){
        ready();
        analog.v=.966f; assert(step(0)==0 && v._throttle==0);
        analog.v=1.5f;
        for(int i=0;i<40;i++)step(0);
        assert(bus.last_da>0 && bus.last_da<=160);
        analog.v=1.f;assert(step(0)<=121);
        analog.v=.83f;assert(step(0)==0);
        analog.v=1.f;assert(step(0)==0);
        for(int i=0;i<40;i++)step(0);
        assert(bus.last_da>0);
        if (isfinite(bad) && bad>4.3f)ramp_to(4.3f);
        analog.latest=bad;analog.override_latest=true;
        assert(step(0)==0 && !v._throttle_valid && !v._ready && v._target_current==0);
        assert(v._pedal_high==(bad>4.3f));
        analog.override_latest=false;
        for(int i=0;i<40;i++)assert(step(0)==0 && !v._ready);
        ready();
        ramp_to(4.3f);for(int i=0;i<30;i++)step(0);
        assert(bus.last_da>0 && !v._pedal_high);
        analog.latest=1.f;analog.override_latest=true;analog.v=bad;
        assert(step(0)==0 && !v._ready && v._target_current==0);
    }
    // Both ADC paths independently trip above 4.3 V; equality is allowed.
    // The mock checks both destination IDs, matching Iq, and RUN clear on STOP.
    for (bool latest_only : {false,true}) {
        ready();
        ramp_to(4.3f);
        for(int i=0;i<50;i++)step(100);
        assert(bus.last_da>0 && v._ready && !v._pedal_high);
        analog.override_latest=true;
        analog.latest=latest_only ? above : 1.2f;
        analog.v=latest_only ? 1.2f : above;
        const unsigned before=bus.sent;
        assert(step(100)==0 && bus.sent==before+2);
        assert(!v._ready && !v._throttle_valid && v._pedal_high && v._target_current==0);
        analog.override_latest=false;
        analog.v=4.2f;
        for(int i=0;i<60;i++)assert(step(0)==0 && !v._ready);
        analog.v=.83f;
        for(int i=0;i<30;i++)assert(step(0)==0 && !v._ready);
        assert(step(0)==0 && v._ready);
        ramp_to(4.17f);
        assert(step(0)>0 && v._throttle_valid && !v._pedal_high);
    }
    puts("PASS 4.300 V accepted, above 4.300 V dual STOP, held pedal blocked, 300 ms recovery");
    for(int mv=967;mv<=4300;mv++){
        ready();
        ramp_to(mv/1000.f);
        int prev=bus.last_da;
        for(int i=0;i<1050;i++){
            const int d=step(100);
            assert(d>=prev && d<=prev+4 && d<=4000);
            prev=d;
        }
        assert(prev==int(v._throttle*4000.0f) || abs(prev-int(v._throttle*4000.0f))<=1);
        assert(prev>0);
        analog.v=.83f;assert(step(100)==0);
    }
    puts("PASS 3334 ramped pedal targets at 1 mV spacing: monotone, 0.4 A/10ms max, final target, immediate zero");
    ready();
    int prev=0;
    for(int mv=966;mv<=4300;mv+=5){
        analog.v=mv/1000.f;
        const int d=step(100);assert(d>=prev && d<=prev+4);prev=d;
    }
    analog.v=above;assert(step(100)==0 && !v._ready);
    ready();ramp_to(4.2f);
    for(int i=0;i<210;i++)step(0);
    assert(v._stall && !v._ready && bus.last_da==0);
    for(int i=0;i<60;i++)assert(step(0)==0 && !v._ready);
    ready();assert(!v._stall);
    v._iq_start.v=20;analog.v=.967f;
    for(int i=0;i<80;i++)step(0);
    assert(bus.last_da==200);
    for(int i=0;i<50;i++) {
        prev=bus.last_da;
        const int d=step(100); assert(d<=prev && d>=81);
    }
    assert(bus.last_da==81);
    analog.v=.83f;assert(step(100)==0);
    analog.v=.967f;for(int i=0;i<90;i++)step(100);
    assert(bus.last_da==81);
    v._iq_start.v=0;
    // Replay average-only and latest-only jumps while driving. Independent
    // test cases manually reset the simulator after observing the latch.
    for (int sign : {1,-1}) {
        pins.f=sign>0; pins.r=sign<0;
        for (float fault_v : {4.10f,4.17f,4.20f,4.30f,5.00f}) {
            for (int path : {0,1,2}) {
                ready();
                ramp_to(1.30f);
                assert(bus.last_da*sign>0);
                const unsigned before=bus.sent;
                analog.override_latest=path!=0;
                analog.latest=path==1?fault_v:1.30f;
                analog.v=path==1?1.30f:fault_v;
                assert(step(100*sign)==0 && bus.sent==before+2);
                assert(v._trip_window==10 && !v._ready && v._target_current==0);
                analog.override_latest=false;
                analog.v=.83f;
                for(int i=0;i<100;i++)assert(step(0)==0 && v.pedal_trip());
                v.manual_arm_completed();
            }
        }
    }
    pins.f=true; pins.r=false;
    for(int n:{1,3,5}) {
        ready();
        const float dv=n==1?1.0f:n==3?1.8f:2.5f;
        for(int i=1;i<=n;i++){
            analog.v=.83f+dv*float(i)/n;
            step(0);
            assert(v.pedal_trip()==(i==n));
        }
        assert(v._trip_window==10*n && bus.last_da==0);
        v.manual_arm_completed();
    }
    ready();
    for(int i=1;i<=20;i++){
        analog.v=.83f+3.34f*i/20;
        step(0);
        if(i==4)assert(bus.last_da==1);
        assert(!v.pedal_trip());
    }
    puts("PASS 200ms synthetic sweep 0.83-4.17 V, first 0.1 A at 40ms");

    analog.v=.83f;assert(step(100)==0 && !v.pedal_trip());
    analog.v=4.17f;bus.fail_once=true;
    assert(step(100)==0 && v.pedal_trip() && !v._stop_queued);
    assert(step(100)==0 && v._stop_queued && v.pedal_trip());
    v.manual_arm_completed();
    GVPedalJump detector;
    assert(!detector.sample(0xfffffff8U,.83f,.83f));
    assert(detector.sample(3U,1.83f,.83f)==10);
    detector.clear();
    assert(!detector.sample(1,.83f,.83f));
    assert(!detector.sample(11,1.829f,1.829f));
    assert(!detector.sample(70,4.2f,4.2f));
    puts("PASS sudden in-range high, forward/reverse, latest/average, 10/30/50 ms, release, STOP retry, wrap");
    pins.f=false; pins.r=true;
    ready();analog.v=1.5f;
    prev=0;
    for(int i=0;i<250;i++){
        const int d=step(-100);assert(d<=prev && d>=prev-4);prev=d;
    }
    assert(prev==-727);
    analog.v=1.501f;assert(step(-100)==-727);
    ramp_to(4.3f,-100);analog.v=4.301f;assert(step(0)==0 && !v._ready);
    ready();ramp_to(4.2f);
    v._iq_rise.v=NAN;assert(step(0)==0 && !v._ready);
    v._iq_rise.v=40;v._iq_start.v=401;assert(step(0)==0 && !v._ready);
    puts("PASS 4.3 V guard, stall latch, assist fade, no boost while coasting, reverse, invalid parameters");
}
