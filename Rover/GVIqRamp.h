#pragma once
#include <stdint.h>

// Unsigned current magnitude. Each millisecond accelerates the slope,
// cruises, or decelerates to meet the target. The command is in 0.1 A.
class GVIqRamp {
public:
    void reset() { *this = GVIqRamp{}; }

    uint16_t step(uint16_t target_dA, uint32_t elapsed_ms, float rise_a_s)
    {
        const uint32_t target = uint32_t(target_dA) * 100000U;
        if (target <= current_uA) {
            current_uA = target;
            slope = 0;
            return target_dA;
        }
        // 1 A/s = 1000 microamps/ms. Reach the rise limit in ~200 ms.
        const uint32_t top = uint32_t(rise_a_s * 1000.0f);
        const uint32_t accel = top / 200U;
        if (!accel || elapsed_ms > 50U) {
            reset();
            return 0;
        }
        if (slope > top) {
            slope = top;
        }
        for (uint32_t i = 0; i < elapsed_ms; ++i) {
            const uint32_t remaining = target - current_uA;
            // Sum of the velocity increments during braking. At 100 A/s
            // the products stay below 2^32, including a live rate change.
            const uint32_t n = (slope + accel - 1U) / accel;
            const uint32_t braking = n ? n * slope - accel * n * (n - 1U) / 2U : 0U;
            if (remaining <= braking) {
                slope = slope > accel ? slope - accel : accel;
            } else if (slope == 0 || remaining > braking + slope + accel) {
                slope = slope + accel < top ? slope + accel : top;
            }
            if (slope >= remaining) {
                current_uA = target;
                slope = 0;
                break;
            }
            current_uA += slope;
        }
        return uint16_t(current_uA / 100000U);
    }

private:
    uint32_t current_uA = 0;
    uint32_t slope = 0;
};
