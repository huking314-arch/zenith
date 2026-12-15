#pragma once

#include <cstdint>

namespace supercap::safety {

// Only fresh, usable feedback can release a low-energy cutoff.
inline constexpr std::uint8_t kCutoffPct = 5;
inline constexpr std::uint8_t kRestartPct = 10;
constexpr bool nextHold(bool held, std::uint8_t pct, bool available)
{
    if (!available || pct > 100U) return held;
    return pct <= kCutoffPct || (held && pct < kRestartPct);
}

struct Input {
    float referee_limit_w{50.0f};
    bool referee_online{false};
    bool cap_online{false};
    bool cap_available{false};
    std::uint8_t energy_pct{0};
    float buffer_energy_j{0.0f};
    bool buffer_valid{false};
    bool fault_safe{false};
    bool energy_hold{false};
};

struct Decision {
    float referee_limit_w{50.0f};
    float target_w{0.0f};
    float boost_w{0.0f};
    bool conservative{true};
    bool discharge_allowed{false};
};

// Stateless safety policy. Slew limiting and the 500 Hz motor limiter remain
// in chassis_task. This module only computes safe bounds and mode decisions.
[[nodiscard]] Decision evaluate(const Input& input, float requested_boost_w);

} // namespace supercap::safety
