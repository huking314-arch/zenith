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
constexpr float kEnergyEmptyPct = kCutoffPct;
constexpr float kEnergyFullBoostPct = 15.0f;
}

static constexpr Decision decide(const Input& input, const float requested_boost_w) {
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

    const bool low_buffer = input.buffer_valid &&
                            input.buffer_energy_j < kBufferReserveJ;
    // Keep driving on base power while recharge inhibits boost.
    if (input.cap_online && (input.energy_hold ||
                             (input.cap_available && input.energy_pct <= kCutoffPct))) {
        out.target_w = low_buffer ? base * kBufferScale : base;
        return out;
    }

    if (!input.cap_online || !input.cap_available) {
        out.target_w = low_buffer ? base * kBufferScale : base;
        out.conservative = true;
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

    if (low_buffer) {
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
// Exercise the complete cutoff/recharge sequence at compile time.
static constexpr bool checkRecovery()
{
    Input in{};
    in.cap_online = in.cap_available = true;
    for (const auto pct : {5, 0, 6, 5, 7, 9}) {
        in.energy_pct = static_cast<std::uint8_t>(pct);
        in.energy_hold = nextHold(in.energy_hold, in.energy_pct, true);
        const auto d = decide(in, 30);
        if (!in.energy_hold || d.target_w != 40 || d.boost_w != 0 || d.discharge_allowed)
            return false;
    }
    in.referee_online = true;
    if (decide(in, 30).target_w != 50) return false;
    in.referee_limit_w = 35;
    if (decide(in, 30).target_w != 35) return false;
    in.buffer_valid = true;
    in.buffer_energy_j = 10;
    if (decide(in, 30).target_w != 28) return false;
    in.fault_safe = true;
    if (decide(in, 30).target_w != 0) return false;
    in.fault_safe = false;
    in.buffer_energy_j = 0;
    if (decide(in, 30).target_w != 28) return false;
    in.cap_online = false;
    if (decide(in, 30).target_w != 28) return false;
    in.buffer_valid = false;
    in.referee_limit_w = 50;
    in.referee_online = false;
    if (!nextHold(true, 99, false) || !nextHold(true, 255, true)) return false;
    in.cap_online = false;
    if (decide(in, 30).target_w != 40) return false;
    in.cap_online = true;
    in.energy_pct = 10;
    in.energy_hold = nextHold(in.energy_hold, in.energy_pct, true);
    if (in.energy_hold || decide(in, 30).target_w != 55) return false;
    in.buffer_valid = true;
    if (decide(in, 30).target_w != 32 || decide(in, 30).boost_w != 0) return false;
    in.buffer_valid = false;
    in.energy_pct = 15;
    if (decide(in, 30).target_w != 70) return false;
    in.referee_online = true;
    if (decide(in, 30).target_w != 80) return false;
    in.energy_pct = 10;
    return decide(in, 30).target_w == 65 && decide(in, 0).target_w == 50;
}
static_assert(checkRecovery());

Decision evaluate(const Input& input, float requested_boost_w)
{
    return decide(input, requested_boost_w);
}

} // namespace supercap::safety
