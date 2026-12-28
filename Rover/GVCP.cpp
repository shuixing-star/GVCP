#include "GVCP.h"

#include <AP_Math/AP_Math.h>
#include <GCS_MAVLink/GCS.h>
#if HAL_CANMANAGER_ENABLED && HAL_MAX_CAN_PROTOCOL_DRIVERS
#include <AP_CANManager/AP_CANManager.h>
#endif

extern const AP_HAL::HAL &hal;

static constexpr float pedal_high_v = 4.3f;

static float pedal_deadband_v(float low, float high)
{
    // Round the 2% boundary to microvolts so 0.966 V stays idle.
    return float(uint32_t((low + 0.02f * (high - low)) * 1.0e6f + 0.5f)) / 1.0e6f;
}

const AP_Param::GroupInfo GVCP::var_info[] = {
    // @Param: ENABLE
    // @DisplayName: Enable local manual vehicle control
    // @Description: 1: STOP preview. 2: local start in Manual, signed Iq to axles 239 and 240.
    // @Values: 0:Disabled,1:STOP preview,2:Local dual Iq
    // @RebootRequired: True
    AP_GROUPINFO("ENABLE", 1, GVCP, _enable, 0),

    // @Param: THR_MIN
    // @DisplayName: Released pedal voltage
    // @Description: Pre-arm voltage must be strictly below it.
    // @Units: V
    AP_GROUPINFO("THR_MIN", 2, GVCP, _thr_min, 0.9f),

    // @Param: THR_MAX
    // @DisplayName: Fully pressed pedal voltage
    // @Description: Measured input voltage at full travel, at least 0.5 V above the released reading.
    // @Units: V
    AP_GROUPINFO("THR_MAX", 3, GVCP, _thr_max, 0.0f),

    // @Param: IQ_MAX
    // @DisplayName: Full pedal Iq
    // @Description: Per-axle amps at full pedal. Mode 2 uses linear current control.
    // @Units: A
    // @Range: 0 400
    AP_GROUPINFO("IQ_MAX", 4, GVCP, _iq_max, 0.0f),

    // Index 5 reserved for the former IQ_SLEW parameter.

    // @Param: RPM_MAX
    // @DisplayName: Preview RPM scale
    // @Description: Mode 1 preview only. Mode 2 ignores this parameter, including zero.
    // @Units: RPM
    // @Range: 0 5000
    AP_GROUPINFO("RPM_MAX", 6, GVCP, _rpm_max, 1000),

    // @Param: IQ_RISE
    // @DisplayName: Peak current rise per motor
    // @Description: Full range S-curve, amperes per second. No bypass.
    // @Range: 1 100
    AP_GROUPINFO("IQ_RISE", 11, GVCP, _iq_rise, 40.0f),

    // @Param: IQ_START
    // @DisplayName: Optional breakaway current
    // @Description: Minimum launch target before motion. Zero disables assist. Calibrate on an isolated rig.
    // @Units: A
    // @Range: 0 400
    AP_GROUPINFO("IQ_START", 12, GVCP, _iq_start, 0.0f),

    AP_GROUPEND
};

GVCP::GVCP()
{
    AP_Param::setup_object_defaults(this, var_info);
}

void GVCP::init()
{
    _enabled = _enable != 0;
    _pedal_iq = _enable == 2;
    if (!_enabled) {
        return;
    }
#if defined(HAL_GVCP_THR_PIN) && defined(HAL_GVCP_FWD_PIN) && defined(HAL_GVCP_REV_PIN)
    _throttle_source = hal.analogin->channel(HAL_GVCP_THR_PIN);
    if (_throttle_source != nullptr &&
        hal.gpio->valid_pin(HAL_GVCP_FWD_PIN) && hal.gpio->valid_pin(HAL_GVCP_REV_PIN)) {
        hal.gpio->pinMode(HAL_GVCP_FWD_PIN, HAL_GPIO_INPUT);
        hal.gpio->pinMode(HAL_GVCP_REV_PIN, HAL_GPIO_INPUT);
        hal.gpio->write(HAL_GVCP_FWD_PIN, 0);
        hal.gpio->write(HAL_GVCP_REV_PIN, 0);
        _inputs_ready = true;
    }
#endif
#if HAL_CANMANAGER_ENABLED && HAL_MAX_CAN_PROTOCOL_DRIVERS
    AP_CANManager *manager = AP_CANManager::get_singleton();
    if (manager == nullptr || !manager->register_driver(AP_CAN::Protocol::MX_CAN, &_can)) {
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "GVCP: check CAN configuration");
    }
#endif
    if (_pedal_iq) {
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "GVCP: Smooth43 JUMP, no RPM limit");
    } else {
        GCS_SEND_TEXT(MAV_SEVERITY_INFO, "GVCP EF preview: STOP only");
    }
}

bool GVCP::calibrated() const
{
    // Require guard bands for pedal short-to-ground/supply detection.
    return _thr_min >= 0.2f && _thr_max <= 4.8f && _thr_max - _thr_min >= 0.5f;
}

// Only used for pre-arm. A low reading cannot authorize motor current.
bool GVCP::boot_idle() const
{
    return _inputs_ready && _throttle_source != nullptr && calibrated() &&
           (!pedal_trip() || (_throttle_valid && _latest_idle)) &&
           !_pedal_high && isfinite(_voltage) && _voltage >= 0.0f && _voltage < _thr_min.get();
}

void GVCP::read_inputs(uint32_t now)
{
#if defined(HAL_GVCP_FWD_PIN) && defined(HAL_GVCP_REV_PIN)
    if (!_inputs_ready) {
        return;
    }
    const bool forward = hal.gpio->read(HAL_GVCP_FWD_PIN);
    const bool reverse = hal.gpio->read(HAL_GVCP_REV_PIN);
    const Gear raw = forward ? (reverse ? Gear::Invalid : Gear::Forward) :
                               (reverse ? Gear::Reverse : Gear::Neutral);
    if (raw != _candidate) {
        // Remove request immediately; accept a new gear after debounce.
        _candidate = raw;
        _candidate_ms = now;
        _gear = Gear::Invalid;
        stop();
    } else if (now - _candidate_ms >= 30) {
        _gear = raw;
    }
#endif
    if (_throttle_source != nullptr) {
        _voltage = _throttle_source->voltage_average();
    }
    // Full travel is calibrated independently of the fixed wiring guard.
    // A valid-looking signal from a floating ground remains undetectable.
    const float latest = _pedal_iq && _throttle_source != nullptr ? _throttle_source->voltage_latest() : _voltage;
    _pedal_high = _pedal_iq && (latest > pedal_high_v || _voltage > pedal_high_v);
    _throttle_valid = _inputs_ready && calibrated() && isfinite(_voltage) &&
                      _voltage >= _thr_min - 0.15f;
    if (_pedal_iq) {
        _throttle_valid = _throttle_valid && !_pedal_high && isfinite(latest) &&
                          latest >= _thr_min.get() - 0.15f;
    } else {
        _throttle_valid = _throttle_valid && _voltage <= _thr_max + 0.15f;
    }
    if (_pedal_iq) {
        _latest_idle = _throttle_valid && latest <= pedal_deadband_v(_thr_min.get(), _thr_max.get());
        if (_throttle_valid || (_pedal_high && isfinite(latest) && isfinite(_voltage))) {
            // Also latch a rapid step across the absolute overvoltage limit.
            const uint8_t hit = _jump.sample(now, constrain_float(_voltage, 0, 6.6f),
                                              constrain_float(latest, 0, 6.6f));
            // Track the released baseline throughout the zero-hold check.
            // A bad input already forces STOP through the voltage guard.
            if (hit && _ready && !pedal_trip()) {
                _trip_window = hit;
                stop();
            }
        } else {
            _jump.clear();
        }
    }
    _throttle = _throttle_valid ?
                constrain_float((_voltage - _thr_min) / (_thr_max - _thr_min), 0, 1) : 0;
    if (_throttle_valid && (_pedal_iq ? _voltage <= pedal_deadband_v(_thr_min.get(), _thr_max.get()) : _throttle <= 0.02f)) {
        _throttle = 0;
    }
}

void GVCP::reset_ramp()
{
    _ramp.reset();
    _target_current = 0;
    _no_motion_ms = 0;
    _moving = false;
    _fade_ms = 0;
    _fade_dA = 0;
}

void GVCP::stop()
{
    _target_rpm = 0;
    reset_ramp();
    _ready = false;
    _zero_timing = false;
    _zero_confirmed = false;
}

// Mission Planner Motor Test, first throttle motor only. Never persist or replay.
bool GVCP::button_preview(float motor, float type, float percent, float seconds)
{
    const bool busy = _duration_ms != 0;
    _duration_ms = 0;
    _preview_rpm = 0;
#if HAL_CANMANAGER_ENABLED && HAL_MAX_CAN_PROTOCOL_DRIVERS
    if (!_enabled || _pedal_iq || busy || !_stop_queued || !_can.stopped() || !_can.config_ok() ||
        !isfinite(motor) || !isfinite(type) || !is_zero(motor-1.0f) || !is_zero(type) ||
        !(percent > 0 && percent <= 100 && seconds >= 0.2f && seconds <= 1.0f) ||
        _rpm_max < 100 || _rpm_max > 5000) {
        return false;
    }
    const float request = _rpm_max.get() * percent * 0.01f;
    if (request < 100 || request > _can.speed_limit()) {
        return false;
    }
    _button_ms = AP_HAL::millis();
    _duration_ms = uint32_t(seconds*1000.0f);
    _preview_rpm = request;
    ++_presses;
    return true;
#else
    (void)busy;
    return false;
#endif
}

bool GVCP::iq_limits_valid() const
{
    return _enable == 2 && isfinite(_iq_max.get()) && _iq_max >= 0.1f && _iq_max <= 400 &&
           isfinite(_iq_start.get()) && _iq_start >= 0 && _iq_start.get() <= _iq_max.get() &&
           isfinite(_iq_rise.get()) && _iq_rise >= 1 && _iq_rise <= 100;
}

bool GVCP::owns_driver(uint8_t index) const
{
#if HAL_CANMANAGER_ENABLED && HAL_MAX_CAN_PROTOCOL_DRIVERS
    const auto *manager = AP_CANManager::get_singleton();
    return _pedal_iq && manager && manager->get_driver(index) == &_can;
#else
    (void)index;
    return false;
#endif
}

const char *GVCP::controller_error() const
{
#if HAL_CANMANAGER_ENABLED && HAL_MAX_CAN_PROTOCOL_DRIVERS
    if (_can.online_nodes() == 0) {
        return "both K2 offline";
    }
    if (!_can.online(0)) {
        return "K2 239 feedback missing";
    }
    if (!_can.online(1)) {
        return "K2 240 feedback missing";
    }
    if (_can.motor(0).faults) {
        return "K2 239 fault";
    }
    if (_can.motor(1).faults) {
        return "K2 240 fault";
    }
    return nullptr;
#else
    return "CAN unavailable";
#endif
}

// One source of truth for the local start request and the GCS explanation.
const char *GVCP::prearm_error() const
{
#if HAL_CANMANAGER_ENABLED && HAL_MAX_CAN_PROTOCOL_DRIVERS
    if (!_pedal_iq || _enable != 2) {
        return "STOP preview: check ENABLE and reboot";
    }
    if (!_inputs_ready) {
        return "pedal or gear pin unavailable";
    }
    if (!calibrated()) {
        return "check THR_MIN and THR_MAX";
    }
    if (!iq_limits_valid()) {
        return "invalid IQ_MAX, IQ_RISE or IQ_START";
    }
    if (AP_HAL::millis() - _last_iq_ms > 50) {
        return "pedal task stale";
    }
    if (_gear == Gear::Invalid) {
        return "F/R conflict or unstable";
    }
    if (_pedal_high) {
        return "pedal >4.3V: check GND";
    }
    if (pedal_trip() && !boot_idle()) {
        return "pedal jump: check wiring, release pedal";
    }
    if (!_prearm_phase || !boot_idle()) {
        return "need 0 <= pedal < THR_MIN";
    }
    if (const char *problem = controller_error()) {
        return problem;
    }
    if (!_stop_queued) {
        return "CAN STOP not queued";
    }
    if (!_can.pair_stopped()) {
        return "axle still moving";
    }
    return _zero_confirmed ? nullptr : "hold below THR_MIN for 300 ms";
#else
    return "CAN unavailable";
#endif
}

#if HAL_CANMANAGER_ENABLED && HAL_MAX_CAN_PROTOCOL_DRIVERS
void GVCP::update_pedal_iq(uint32_t now, bool manual_mode, bool output_enabled)
{
    const uint32_t elapsed = now - _last_iq_ms;
    _last_iq_ms = now;
    if (!is_zero(_thr_min.get() - _last_min_v) || !is_zero(_thr_max.get() - _last_max_v)) {
        _last_min_v = _thr_min.get();
        _last_max_v = _thr_max.get();
        stop();
    }
    const uint8_t seen = _can.seen_nodes();
    if (seen != _seen_nodes || (_ready && !output_enabled)) {
        stop();
        _seen_nodes = seen;
    }
    // Disarmed or output inhibited: always request STOP. Never carry this
    // timer into the independent, calibrated zero check for drive readiness.
    if (!output_enabled) {
        if (!_prearm_phase) { stop(); }
        _prearm_phase = true;
        _stop_queued = _can.send_iq_pair(0);
        if (!manual_mode || elapsed > 50 || !iq_limits_valid() || !_stop_queued ||
            _gear == Gear::Invalid || !boot_idle() || !_can.pair_stopped()) {
            stop();
        } else if (!_zero_timing) {
            _zero_ms = now;
            _zero_timing = true;
        } else {
            _zero_confirmed = now - _zero_ms >= 300U;
        }
        return;
    }
    if (_prearm_phase) {
        _prearm_phase = false;
        stop();
    }
    const float front = _can.motor(0).rpm;
    const float rear = _can.motor(1).rpm;
    const bool in_gear = _gear == Gear::Forward || _gear == Gear::Reverse;
    const int8_t direction = _gear == Gear::Reverse ? -1 : 1;
    if (_throttle_valid && is_zero(_throttle) && _can.pair_stopped()) {
        _stall = false;
    }
    if (pedal_trip() || !manual_mode || elapsed > 50 || !iq_limits_valid() || !_throttle_valid || _stall ||
        _gear == Gear::Invalid || !_can.pair_healthy() ||
        (in_gear && (front * direction < -10 || rear * direction < -10))) {
        stop();
    } else if (!_ready) {
        // Confirm a valid released input after output permission and interruptions.
        // Once driving, lifting and reapplying the pedal while coasting is allowed.
        _ready = false;
        if (!is_zero(_throttle) || !_latest_idle || !_can.pair_stopped()) {
            stop();
        } else if (!_zero_timing) {
            _zero_timing = true;
            _zero_ms = now;
        } else {
            _zero_confirmed = now - _zero_ms >= 300;
            _ready = output_enabled && in_gear && _zero_confirmed;
        }
    }

    int16_t da = 0;
    if (!_ready || !in_gear || is_zero(_throttle)) {
        reset_ramp();
    } else {
        const float f = front * direction;
        const float r = rear * direction;
        const uint16_t normal = uint16_t(_throttle * _iq_max.get() * 10.0f);
        uint16_t demand = normal;
        if (!_moving && (f > 10.0f || r > 10.0f)) {
            // Never introduce a boost when the pedal is reapplied while coasting.
            _moving = true;
            _fade_dA = uint16_t(fabsf(_target_current) * 10.0f + 0.5f);
            const uint16_t assist = uint16_t(_iq_start.get() * 10.0f);
            if (_fade_dA > assist) {
                _fade_dA = assist;
            }
        }
        if (!_moving) {
            const uint16_t floor_dA = uint16_t(_iq_start.get() * 10.0f);
            if (floor_dA > demand) {
                demand = floor_dA;
            }
        } else if (_fade_ms < 500U) {
            _fade_ms += elapsed;
            if (_fade_ms < 500U && _fade_dA > normal) {
                demand += uint16_t(uint32_t(_fade_dA - normal) * (500U - _fade_ms) / 500U);
            }
        }
        const uint16_t max_dA = uint16_t(_iq_max.get() * 10.0f);
        da = direction * int16_t(_ramp.step(demand > max_dA ? max_dA : demand,
                                             elapsed, _iq_rise.get()));
        if (da != 0 && (f <= 10.0f || r <= 10.0f)) {
            _no_motion_ms += elapsed;
            if (_no_motion_ms >= 2000U) {
                _stall = true;
                stop();
                da = 0;
                GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "GVCP: no motion, release pedal");
            }
        } else {
            _no_motion_ms = 0;
        }
    }
    _target_current = da * 0.1f;
    _stop_queued = false;
    if (da != 0 && _can.send_iq_pair(da)) {
        return;
    }
    if (da != 0) {
        stop();
    }
    _stop_queued = _can.send_iq_pair(0);
    if (!_stop_queued) {
        stop();
    }
}
#endif

void GVCP::update(bool manual_mode, bool output_enabled)
{
    if (!_enabled) {
        return;
    }
    const uint32_t now = AP_HAL::millis();
    read_inputs(now);
#if HAL_CANMANAGER_ENABLED && HAL_MAX_CAN_PROTOCOL_DRIVERS
    _can.update();
    if (_pedal_iq) {
        update_pedal_iq(now, manual_mode, output_enabled);
        report(now);
        return;
    }
    const bool direction_valid = _gear == Gear::Forward || _gear == Gear::Reverse;
    if (!manual_mode || !_throttle_valid || !direction_valid || !_can.healthy() ||
        !isfinite(_iq_max.get()) || _iq_max <= 0 || _iq_max > 400 ||
        _rpm_max < 0 || _rpm_max > 5000) {
        stop();
    } else {
        // Preview requires a fresh released pedal and stopped motors after a fault or shift.
        if (!_ready) {
            if (is_zero(_throttle) && _can.stopped()) {
                if (!_zero_timing) {
                    _zero_timing = true;
                    _zero_ms = now;
                }
                _ready = now - _zero_ms >= 300;
            } else {
                _zero_timing = false;
            }
        }
        if (_ready) {
            // 仅用于 Mission Planner 显示，正挡为正，倒挡为负。
            const float pedal = _gear == Gear::Forward ? _throttle : -_throttle;
            _target_current = _iq_max * pedal;
            _target_rpm = _rpm_max.get() * pedal;
        }
    }
    // Mode 1 remains a STOP-only preview.
    _stop_queued = _can.send_stop();
    if (_stop_queued) {
        _can.poll_config();
    } else {
        stop();
    }
#else
    stop();
#endif
#if HAL_CANMANAGER_ENABLED && HAL_MAX_CAN_PROTOCOL_DRIVERS
    if (!_stop_queued || !_can.stopped() || !_can.config_ok() || now-_button_ms >= _duration_ms) {
        _preview_rpm = 0;
        _duration_ms = 0;
    }
#endif
    report(now);
}

uint16_t GVCP::blocks() const
{
    // P1 has no verified E-stop input or signed-off bench envelope.
    // Never infer either from K2 telemetry, the pedal scale or a software switch.
    const BenchPermit::Hardware hardware {};
    BenchPermit::Sample sample {};
#if HAL_CANMANAGER_ENABLED && HAL_MAX_CAN_PROTOCOL_DRIVERS
    const auto &m = _can.motor(0);
    sample = {_can.online(), m.faults != 0, _can.config_ok(), _stop_queued,
              m.rpm, m.current, m.voltage, _can.command_limit(), _can.speed_limit()};
#endif
    return BenchPermit::evaluate(hardware, sample);
}

void GVCP::report(uint32_t now)
{
    if (now - _last_report_ms < 200) {
        return;
    }
    _last_report_ms = now;
    gcs().send_named_float("GV_IQ_MODE", _pedal_iq ? 1.0f : 0.0f);
    if (!_pedal_iq) {
        gcs().send_named_float("GV_BLOCK", float(blocks()));
    }
    if (_pedal_iq) {
        gcs().send_named_float("GV_STALL", _stall ? 1.0f : 0.0f);
        gcs().send_named_float("GV_JUMP", float(_trip_window));
        gcs().send_named_float("GV_THR_HI", _pedal_high ? 1.0f : 0.0f);
        gcs().send_named_float("GV_LTMIN", boot_idle() ? 1.0f : 0.0f);
        gcs().send_named_float("GV_ARM_OK", can_arm() ? 1.0f : 0.0f);
    }
    gcs().send_named_float("GV_VOLT", _voltage);
    gcs().send_named_float("GV_THR", _throttle * 100);
    gcs().send_named_float("GV_GEAR", float(uint8_t(_gear)));
    gcs().send_named_float("GV_VALID", (_throttle_valid && !pedal_trip()) ? 1.0f : 0.0f);
    gcs().send_named_float("GV_IQ_REQ", _target_current);
#if HAL_CANMANAGER_ENABLED && HAL_MAX_CAN_PROTOCOL_DRIVERS
    gcs().send_named_float("GV_RPM_REQ", _target_rpm);
    const bool online = _pedal_iq ? (_can.online_nodes() == 3U) : _can.online();
    gcs().send_named_float("GV_ONLINE", online ? 1.0f : 0.0f);
    gcs().send_named_float("GV_TX_Q", (_stop_queued || (_pedal_iq && !is_zero(_target_current))) ? 1.0f : 0.0f);
    gcs().send_named_float("GV_READY", _ready ? 1.0f : 0.0f);
    const bool healthy = _pedal_iq ? _can.pair_healthy() : _can.healthy();
    gcs().send_named_float("GV_CAN_OK", healthy ? 1.0f : 0.0f);
    if (_pedal_iq) {
        gcs().send_named_float("GV_NODES", float(_can.online_nodes()));
        gcs().send_named_float("GV_R_RPM", _can.motor(1).rpm);
        gcs().send_named_float("GV_R_IQ", _can.motor(1).current);
        gcs().send_named_float("GV_R_V", _can.motor(1).voltage);
        gcs().send_named_float("GV_R_FAULT", float(_can.motor(1).faults));
    } else {
        gcs().send_named_float("GV_BTN_N", float(_presses));
        gcs().send_named_float("GV_BTN_SIM", _preview_rpm);
        gcs().send_named_float("GV_CFG_OK", _can.config_ok() ? 1.0f : 0.0f);
        gcs().send_named_float("GV_K2_A", _can.command_limit());
        gcs().send_named_float("GV_K2_RPM", _can.speed_limit());
    }
    gcs().send_named_float("GV_F_RPM", _can.motor(0).rpm);
    gcs().send_named_float("GV_F_IQ", _can.motor(0).current);
    gcs().send_named_float("GV_F_V", _can.motor(0).voltage);
    gcs().send_named_float("GV_F_FAULT", float(_can.motor(0).faults));
#endif
}
