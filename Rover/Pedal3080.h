#pragma once

namespace Pedal3080 {
// x 是原始归一化油门。死区末端连续起步，30% 对应 80% 的每轴 Iq 上限。
// 输入有效性、挡位、就绪、故障和 CAN 量化由调用方处理。
inline float fraction(float x)
{
    if (!(x > 0.02f) || x > 1.0f) {
        return 0.0f;
    }
    if (x < 0.30f) {
        return 0.80f * ((x - 0.02f) / (0.30f - 0.02f));
    }
    return 0.80f + 0.20f * ((x - 0.30f) / (1.0f - 0.30f));
}
}
