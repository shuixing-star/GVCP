#pragma once
#include <stdint.h>

// Both channels below come from a single ADC. Compare like with like:
// filtering lag between the average and latest value is NOT a pedal step.
class GVPedalJump {
public:
    void clear() { used = 0; head = 0; }

    // Called with validated input only. Use millivolts so inclusive boundaries
    // do not depend on subtraction roundoff. Return nominal window in ms.
    uint8_t sample(uint32_t now, float avg_v, float latest_v)
    {
        const Point p {now, uint16_t(avg_v * 1000.f + .5f),
                       uint16_t(latest_v * 1000.f + .5f)};
        uint8_t hit = 0;
        for (uint8_t i = 0; i < used; ++i) {
            const Point &old = history[i];
            const uint32_t age = now - old.time;
            // 100 Hz scheduler, with up to 2 ms timestamp jitter.
            if (age > 52U) {
                continue;
            }
            const uint8_t window = age <= 12U ? 10 : (age <= 32U ? 30 : 50);
            const int limit = window == 10 ? 1000 : (window == 30 ? 1800 : 2500);
            if ((int(p.avg) - old.avg >= limit || int(p.latest) - old.latest >= limit) &&
                (hit == 0 || window < hit)) {
                hit = window;
            }
        }
        history[head] = p;
        head = (head + 1U) % capacity;
        if (used < capacity) {
            ++used;
        }
        return hit;
    }
private:
    struct Point { uint32_t time; uint16_t avg; uint16_t latest; };
    static constexpr uint8_t capacity = 12;
    Point history[capacity] {};
    uint8_t head = 0;
    uint8_t used = 0;
};
