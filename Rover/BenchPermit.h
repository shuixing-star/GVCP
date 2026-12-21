#pragma once
#include <stdint.h>
#include <math.h>

// This profile is not writable through MAVLink. A missing measurement fails closed.
struct BenchPermit {
    enum Block : uint16_t {
        Link=1, Fault=2, Config=4, StopTx=8, Motion=16, Emergency=32,
        Limits=64, Current=128, Speed=256, Voltage=512, Board=1024
    };
    struct Hardware {
        bool feedback_valid;
        bool emergency_released;
        float allowed_a;
        float allowed_rpm;
        float low_v;
        float high_v;
        bool drive_validated;
    };
    struct Sample {
        bool online;
        bool fault;
        bool config_ok;
        bool stop_tx;
        float rpm;
        float iq;
        float volts;
        float k2_a;
        float k2_rpm;
    };
    static uint16_t evaluate(const Hardware &h, const Sample &s)
    {
        uint16_t mask = 0;
        if (!s.online) { mask |= Link; }
        if (s.fault) { mask |= Fault; }
        if (!s.config_ok) { mask |= Config; }
        if (!s.stop_tx) { mask |= StopTx; }
        if (!isfinite(s.rpm) || fabsf(s.rpm)>10.0f) { mask |= Motion; }
        if (!h.feedback_valid || !h.emergency_released) { mask |= Emergency; }
        if (!(isfinite(h.allowed_a) && isfinite(h.allowed_rpm) && isfinite(h.low_v) &&
              isfinite(h.high_v) && h.allowed_a>0 && h.allowed_rpm>=100 &&
              h.low_v>0 && h.high_v>h.low_v)) {
            mask |= Limits;
        } else {
            if (!(isfinite(s.iq) && fabsf(s.iq)<h.allowed_a && s.k2_a>0 && s.k2_a<=h.allowed_a)) {
                mask |= Current;
            }
            if (!(s.k2_rpm>=100 && s.k2_rpm<=h.allowed_rpm)) { mask |= Speed; }
            if (!(s.volts>=h.low_v && s.volts<=h.high_v)) { mask |= Voltage; }
        }
        if (!h.drive_validated) { mask |= Board; }
        return mask;
    }
    static const char *reason(uint16_t m)
    {
        if (m & Link) { return "CAN offline"; }
        if (m & Fault) { return "K2 fault"; }
        if (m & StopTx) { return "STOP not queued"; }
        if (m & Motion) { return "motor not stopped"; }
        if (m & Config) { return "K2 config unavailable"; }
        if (m & Emergency) { return "E-stop unverified or active"; }
        if (m & Limits) { return "bench limits missing"; }
        if (m & Current) { return "current outside bench limits"; }
        if (m & Speed) { return "RPM limit mismatch"; }
        if (m & Voltage) { return "bus voltage out of range"; }
        if (m & Board) { return "drive not validated"; }
        return m ? "unknown interlock" : "checks passed";
    }
};
