#include "supercap_safety.hpp"

#include <algorithm>
#include <cmath>

namespace supercap::safety {
namespace {
// 本队底盘功率上限 50 W（裁判测试模式可能下发 80 W，这里不采纳）
constexpr float kDefaultRefereeLimitW = 50.0f;
constexpr float kMinRefereeLimitW = 30.0f;
constexpr float kMaxRefereeLimitW = 255.0f;
constexpr float kOfflineMarginW = 10.0f;
constexpr float kBufferReserveJ = 30.0f;
constexpr float kBufferScale = 0.80f;
constexpr float kEnergyEmptyPct = 5.0f;
constexpr float kEnergyFullBoostPct = 15.0f;
}

Decision evaluate(const Input& input, const float requested_boost_w) {
    Decision out{};
    const float raw_ref = std::isfinite(input.referee_limit_w)
                              ? input.referee_limit_w
                              : kDefaultRefereeLimitW;
    out.referee_limit_w = std::clamp(raw_ref, kMinRefereeLimitW,
                                     kMaxRefereeLimitW);
    const float boost = std::isfinite(requested_boost_w)
                            ? std::clamp(requested_boost_w, 0.0f, 300.0f)
                            : 0.0f;

    if (input.fault_safe) {
        out.target_w = 0.0f;
        return out;
    }

    // 裁判数据缺失时不能发出 0 W 的控制帧，先退回保守值等 USART1 解析出数据。
    // 注意 base 在"缓冲能量不足"分支里会被打折，所以这里不能是 const。
    float base = input.referee_online
                     ? out.referee_limit_w
                     : std::max(kMinRefereeLimitW,
                                out.referee_limit_w - kOfflineMarginW);

    // A missing or unavailable capacitor means no boost. The chassis can
    // continue at a conservative referee-based target without borrowing from
    // the capacitor. A valid capacitor below 5% must stop discharge entirely.
    if (!input.cap_online || !input.cap_available) {
        out.target_w = std::max(0.0f, base);
        out.conservative = true;
        return out;
    }

    if (input.energy_pct <= kEnergyEmptyPct) {
        out.target_w = 0.0f;
        return out;
    }

    float effective_boost = 0.0f;
    if (input.energy_pct >= kEnergyFullBoostPct) {
        effective_boost = boost;
    } else {
        const float ratio =
            (static_cast<float>(input.energy_pct) - kEnergyEmptyPct) /
            (kEnergyFullBoostPct - kEnergyEmptyPct);
        effective_boost = boost * std::clamp(ratio, 0.0f, 1.0f);
    }

    if (input.buffer_energy_j > 0.0f &&
        input.buffer_energy_j < kBufferReserveJ) {
        base *= kBufferScale;
        effective_boost = 0.0f;
        out.conservative = true;
    } else {
        out.conservative = effective_boost <= 0.0f;
    }

    out.boost_w = effective_boost;
    out.target_w = std::max(0.0f, base + effective_boost);
    out.discharge_allowed = effective_boost > 0.0f || base > 0.0f;
    return out;
}
} // namespace supercap::safety
