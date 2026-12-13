#include "ChassisPowerLimiter.hpp"

#include <array>
#include <cassert>
#include <cmath>
#include <iostream>
#include <limits>

using zenith::power::ChassisPowerLimiter;
using zenith::power::MotorPowerModelParams;

int main() {
    ChassisPowerLimiter limiter;
    const std::array<float, 4> rpm{800.0f, 800.0f, 800.0f, 800.0f};
    const std::array<float, 4> low{1000.0f, 1000.0f, 1000.0f, 1000.0f};

    const auto passthrough = limiter.limit(low, rpm, 200.0f);
    assert(!passthrough.was_limited);
    assert(passthrough.limitedrawcurrent == low);

    const auto limited = limiter.limit({6000.0f, 6000.0f, 6000.0f, 6000.0f},
                                       rpm, 60.0f);
    assert(limited.was_limited);
    assert(limited.predictedlimitedpower_w <= 60.001f);

    // Asymmetric load: the high-power wheel must be reduced while the
    // low-power wheel remains a valid finite command.
    const auto asymmetric = limiter.limit(
        {16000.0f, 2000.0f, 2000.0f, 2000.0f},
        {3000.0f, 1500.0f, 1500.0f, 1500.0f}, 40.0f);
    assert(asymmetric.was_limited);
    assert(asymmetric.limitedrawcurrent[0] < 12000.0f);
    for (const float current : asymmetric.limitedrawcurrent)
        assert(std::isfinite(current));

    const std::array<float, 4> braking{-4000.0f, -4000.0f, -4000.0f, -4000.0f};
    const auto braking_result = limiter.limit(braking, rpm, 60.0f);
    for (const float current : braking_result.limitedrawcurrent)
        assert(current <= 0.0f);

    // A very low target must not turn a positive command into a negative one.
    const auto direction_guard = limiter.limit(
        {2000.0f, 2000.0f, 2000.0f, 2000.0f},
        {6000.0f, 6000.0f, 6000.0f, 6000.0f}, 20.0f);
    for (const float current : direction_guard.limitedrawcurrent)
        assert(current >= 0.0f);

    const auto zero = limiter.limit(low, rpm, -1.0f);
    for (const float current : zero.limitedrawcurrent) assert(current == 0.0f);

    const float nan = std::numeric_limits<float>::quiet_NaN();
    const auto invalid = limiter.limit({nan, 1000.0f, 1000.0f, 1000.0f},
                                       rpm, 60.0f);
    for (const float current : invalid.limitedrawcurrent)
        assert(std::isfinite(current));

    MotorPowerModelParams difficult{};
    difficult.cidlew = 100.0f;
    ChassisPowerLimiter difficult_limiter{difficult};
    const auto no_root = difficult_limiter.limit(low, rpm, 1.0f);
    for (const float current : no_root.limitedrawcurrent)
        assert(std::isfinite(current));

    std::cout << "SC3 ChassisPowerLimiter tests passed\n";
}
