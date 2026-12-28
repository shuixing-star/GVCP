#pragma once
#include <stdint.h>

// 单台 239 号 K2。只接受瞬时指令，绝不从参数或油门恢复上次转速。
class BenchSpeed {
public:
    enum class State : uint8_t { Locked, ZeroHold, Ready, Running };
    struct Limits {
        int32_t request_rpm;
        int32_t trip_rpm;
        float trip_iq;
        float min_v;
        float max_v;
    };

    State state() const { return _state; }
    void reset() {
        _state = State::Locked;
        _have_input = false;
        _rpm = 0;
    }

    // 每条命令为有符号机械转速。持续收到零请求后，才接受一次有时限的定速点动。
    void input(int32_t rpm, uint32_t now) {
        if (!_have_input || now - _last_input >= 150U) {
            reset();
        }
        _last_input = now;
        _have_input = true;
        if (_state == State::Running && rpm != _rpm) {
            reset();
        }
        _rpm = rpm;
    }

    int16_t step(uint32_t now, const Limits &lim, bool permitted, bool healthy,
                 float speed, float iq, float volts) {
        const bool gap = _started && now - _last_tick > 100U;
        _started = true;
        _last_tick = now;
        // 比较式采用正向条件，拒绝无效值和 NaN。反馈保护不替代控制器硬件限流。
        if (gap || !permitted || !healthy || !_have_input || now - _last_input >= 150U ||
            !(lim.request_rpm >= 100 && lim.request_rpm < lim.trip_rpm && lim.trip_rpm <= 32000 &&
              lim.trip_iq > 0 && lim.min_v > 0 && lim.max_v > lim.min_v &&
              volts >= lim.min_v && volts <= lim.max_v &&
              iq > -lim.trip_iq && iq < lim.trip_iq &&
              speed > -lim.trip_rpm && speed < lim.trip_rpm)) {
            reset();
            return 0;
        }
        if (_state == State::Running) {
            if (now - _run_since >= 1000U || (_rpm > 0 ? speed < -10 : speed > 10) ||
                _rpm > lim.request_rpm || _rpm < -lim.request_rpm) {
                reset();
            }
        } else if (speed < -10 || speed > 10) {
            reset();
        } else if (_rpm == 0) {
            if (_state == State::Locked) {
                _zero_since = now;
                _state = State::ZeroHold;
            } else if (now - _zero_since >= 500U) {
                _state = State::Ready;
            }
        } else if (_state == State::Ready &&
                   (_rpm >= 100 || _rpm <= -100) &&
                   _rpm <= lim.request_rpm && _rpm >= -lim.request_rpm) {
            _state = State::Running;
            _run_since = now;
        } else {
            reset();
        }
        return _state == State::Running ? int16_t(_rpm) : 0;
    }

private:
    State _state = State::Locked;
    int32_t _rpm = 0;
    bool _have_input = false;
    bool _started = false;
    uint32_t _last_input = 0;
    uint32_t _last_tick = 0;
    uint32_t _zero_since = 0;
    uint32_t _run_since = 0;
};
