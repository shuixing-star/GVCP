#include "AP_MX_CAN.h"
#include <string.h>

#if HAL_CANMANAGER_ENABLED && HAL_MAX_CAN_PROTOCOL_DRIVERS
#include <AP_Math/AP_Math.h>

static constexpr uint8_t first_node = 0xEF;
static constexpr uint32_t status_timeout_ms = 200;

static uint16_t get_le16(const uint8_t *data)
{
    return uint16_t(data[0]) | (uint16_t(data[1]) << 8);
}

bool AP_MX_CAN::add_interface(AP_HAL::CANIface *can_iface)
{
    // V1 uses a single dedicated CAN interface.
    if (_can_iface != nullptr || can_iface == nullptr || !can_iface->is_initialized()) {
        return false;
    }
    _can_iface = can_iface;
    return true;
}

void AP_MX_CAN::init(uint8_t, bool)
{
    // Serviced by the Rover scheduler, not a separate thread.
}

void AP_MX_CAN::update()
{
    if (_can_iface == nullptr) {
        return;
    }
    // 非阻塞执行 ChibiOS 发送超时清理、错误检查和 Bus-Off 恢复。
    bool want_read = true;
    bool want_write = false;
    (void)_can_iface->select(want_read, want_write, nullptr, AP_HAL::micros64());

    // Bound work per invocation, including unrelated CAN traffic.
    for (uint8_t i = 0; i < 32; i++) {
        AP_HAL::CANFrame frame;
        uint64_t timestamp_us;
        AP_HAL::CANIface::CanIOFlags flags;
        if (_can_iface->receive(frame, timestamp_us, flags) != 1) {
            break;
        }
        const uint64_t now = AP_HAL::micros64();
        if (timestamp_us > now || now - timestamp_us > status_timeout_ms * 1000ULL) {
            continue;
        }
        handle_frame(frame, uint32_t(timestamp_us / 1000U));
    }
}

void AP_MX_CAN::handle_frame(const AP_HAL::CANFrame &frame, uint32_t timestamp_ms)
{
    if (!frame.isExtended() || frame.isRemoteTransmissionRequest() ||
        frame.isErrorFrame() || frame.isCanFDFrame() || frame.dlc > 8) {
        return;
    }
    const uint32_t id = frame.id & AP_HAL::CANFrame::MaskExtID;
    if (id == 0x5D0U || id == 0x7D0U) {
        read_fragment(id, frame.data, frame.dlc, timestamp_ms);
        return;
    }
    if (frame.dlc != 8) {
        return;
    }
    const uint8_t node = id & 0xFF;
    if (node != first_node && node != first_node + 1U) {
        return;
    }
    Motor &m = _motor[node - first_node];

    switch (id & 0x1FFFFF00U) {
    case 0x1801D000U:
        m.voltage = get_le16(frame.data) * 0.1f;
        m.current = (int32_t(get_le16(&frame.data[4])) - 32000) * 0.1f;
        m.rpm = int32_t(get_le16(&frame.data[6])) - 32000;
        m.status1_ms = timestamp_ms;
        m.status1_received = true;
        break;
    case 0x1802D000U:
        m.faults = uint32_t(frame.data[3]) |
                   (uint32_t(frame.data[4]) << 8) |
                   (uint32_t(frame.data[5]) << 16);
        m.status2_ms = timestamp_ms;
        m.status2_received = true;
        break;
    }
}

bool AP_MX_CAN::online(uint8_t index) const
{
    if (_can_iface == nullptr || !_can_iface->is_initialized() || _can_iface->is_busoff()) {
        return false;
    }
    const uint32_t now = AP_HAL::millis();
    // 两种状态帧分别检查新鲜度，避免只收到电压时误报健康。
    if (index >= 2) {
        return false;
    }
    const Motor &m = _motor[index];
    return m.status1_received && m.status2_received &&
           now - m.status1_ms <= status_timeout_ms &&
           now - m.status2_ms <= status_timeout_ms;
}

bool AP_MX_CAN::healthy() const
{
    return online() && _motor[0].faults == 0;
}

bool AP_MX_CAN::stopped() const
{
    return healthy() && fabsf(_motor[0].rpm) <= 10.0f;
}

bool AP_MX_CAN::send_stop()
{
    _jog.reset();
    return send_command(0);
}

bool AP_MX_CAN::service_jog(const BenchSpeed::Limits &limits, bool permit)
{
    const Motor &m = _motor[0];
    const int16_t rpm = _jog.step(AP_HAL::millis(), limits, permit, healthy(),
                                  m.rpm, m.current, m.voltage);
    if (!send_command(rpm)) {
        _jog.reset();
        if (rpm != 0) {
            (void)send_command(0);
        }
        return false;
    }
    return true;
}

bool AP_MX_CAN::send_command(int16_t rpm)
{
    if (_can_iface == nullptr || !_can_iface->is_initialized() || _can_iface->is_busoff()) {
        return false;
    }
    // Nonzero SPEED frames are reserved for offline jog tests.
#if !defined(GVCP_FAKE_CAN_TEST) || defined(CONFIG_HAL_BOARD)
    if (rpm != 0) {
        return false;
    }
#endif
    // K2 V171 使用机械 RPM，小端偏移编码。停车必须同时清除 RUN 和速度位。
    const uint16_t speed = uint16_t(32000 + int32_t(rpm));
    const uint8_t mode = rpm == 0 ? 0U : 3U;
    return queue_command(first_node, 32000U, speed, mode, _heartbeat++);
}

// Remember both status IDs throughout this boot. A missing node that has
// already reported must never be silently dropped from the health check.
uint8_t AP_MX_CAN::seen_nodes() const
{
    const bool front = _motor[0].status1_received || _motor[0].status2_received;
    const bool rear = _motor[1].status1_received || _motor[1].status2_received;
    return (front ? 1U : 0U) | (rear ? 2U : 0U);
}

uint8_t AP_MX_CAN::online_nodes() const
{
    return (online(0) ? 1U : 0U) | (online(1) ? 2U : 0U);
}

bool AP_MX_CAN::pair_healthy() const
{
    const uint8_t seen = seen_nodes();
    return seen != 0 && online_nodes() == seen && !_motor[0].faults && !_motor[1].faults;
}

bool AP_MX_CAN::pair_stopped() const
{
    return pair_healthy() && fabsf(_motor[0].rpm) <= 10 && fabsf(_motor[1].rpm) <= 10;
}

bool AP_MX_CAN::send_iq_pair(int16_t deciamps)
{
    if (_can_iface == nullptr || !_can_iface->is_initialized() || _can_iface->is_busoff() ||
        deciamps < -4000 || deciamps > 4000 || (deciamps != 0 && !pair_healthy())) {
        return false;
    }
    // Same per-motor Iq, RUN and sequence. STOP clears RUN and speed mode.
    const uint16_t current = uint16_t(32000 + int32_t(deciamps));
    const uint8_t mode = deciamps == 0 ? 0U : 1U;
    const uint8_t seq = _heartbeat++;
    const bool front = queue_command(first_node, current, 32000U, mode, seq);
    if (!front && deciamps != 0) {
        return false; // caller immediately retries STOP on both addresses
    }
    const bool rear = queue_command(first_node + 1U, current, 32000U, mode, seq);
    return front && rear;
}

bool AP_MX_CAN::queue_command(uint8_t node, uint16_t current, uint16_t speed,
                              uint8_t mode, uint8_t heartbeat)
{
    const uint8_t data[8] {uint8_t(current), uint8_t(current >> 8), uint8_t(speed), uint8_t(speed >> 8),
                           mode, 0, 0, heartbeat};
    const uint32_t id = 0x0C0100D0U | (uint32_t(node) << 8);
    const AP_HAL::CANFrame frame(id | AP_HAL::CANFrame::FlagEFF, data, sizeof(data));
    return _can_iface->send(frame, AP_HAL::micros64() + 2000,
                            AP_HAL::CANIface::AbortOnError) == 1;
}
#endif

#if HAL_CANMANAGER_ENABLED && HAL_MAX_CAN_PROTOCOL_DRIVERS
// V171 COMM_GET_CUSTOM_CONFIG, page 0. No writes or default-page requests.
void AP_MX_CAN::poll_config()
{
    const uint32_t now = AP_HAL::millis();
    if (!stopped()) {
        _pending = _valid_config = false;
        return;
    }
    if (now - _read_ms < (_valid_config ? 10000U : 3000U)) {
        return;
    }
    _read_ms = now;
    _used = 0;
    _valid_config = false;
    const uint8_t get[] = {0xD0, 0, 93, 0};
    const AP_HAL::CANFrame query(AP_HAL::CANFrame::FlagEFF | 0x8EFU, get, sizeof(get));
    _pending = _can_iface->send(query, AP_HAL::micros64()+2000U,
                                AP_HAL::CANIface::AbortOnError) == 1;
}

static float k2_float(const uint8_t *d)
{
    const uint32_t bits = uint32_t(d[0])<<24 | uint32_t(d[1])<<16 | uint32_t(d[2])<<8 | d[3];
    float result;
    memcpy(&result, &bits, sizeof(result));
    return result;
}

void AP_MX_CAN::read_fragment(uint32_t id, const uint8_t *d, uint8_t n, uint32_t stamp)
{
    if (!_pending || stamp - _read_ms > 500U) {
        return;
    }
    if (id == 0x5D0U) {
        if (n < 2 || d[0] != _used || _used+n-1U > sizeof(_page)) {
            _pending = false;
            return;
        }
        memcpy(_page+_used, d+1, n-1U);
        _used += n-1U;
        return;
    }
    _pending = false;
    const uint8_t header[] = {93,0,0xC1,0xE7,0xBC,0x88};
    if (n != 6 || d[0] != first_node || d[1] != 1 || d[2] != 0 ||
        d[3] != sizeof(_page) || _used != sizeof(_page) ||
        memcmp(_page,header,sizeof(header)) != 0) {
        return;
    }
    uint16_t crc = 0;
    for (uint8_t b : _page) {
        crc ^= uint16_t(b)<<8;
        for (unsigned j=0; j<8; ++j) {
            crc = uint16_t((crc<<1) ^ ((crc & 0x8000U) ? 0x1021U : 0U));
        }
    }
    if (crc != (uint16_t(d[4])<<8 | d[5])) {
        return;
    }
    // Page prefix 6 bytes, then max_speed_rpm and command_current_max_a at indices 14,15.
    _limit_rpm = k2_float(_page+62);
    _limit_a = k2_float(_page+66);
    _valid_config = isfinite(_limit_rpm) && isfinite(_limit_a) &&
                    _limit_rpm > 0 && _limit_a > 0;
}
#endif
