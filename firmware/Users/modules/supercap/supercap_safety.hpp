#pragma once

#include <cstdint>

namespace supercap::safety {

struct Input {
    float referee_limit_w{50.0f};
    bool referee_online{false};
    bool cap_online{false};
    bool cap_available{false};
    std::uint8_t energy_pct{0};
    float buffer_energy_j{0.0f};
    bool fault_safe{false};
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
