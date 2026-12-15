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

    const auto limited = limiter.limit({10000.0f, 10000.0f, 10000.0f, 10000.0f},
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

    // SC5 segmented calibration: fixed low/high ki2 and idle term, with a
    // continuous transition between 80 W and 100 W.
    MotorPowerModelParams segmented{};
    segmented.ki2 = 5.5169e-8f;
    segmented.kw2 = 3.5757e-8f;
    segmented.cidlew = 0.05f;
    segmented.highki2 = segmented.ki2;
    segmented.highkw2 = 6.421591e-7f;
    segmented.highcidlew = segmented.cidlew;
    segmented.segmentthresholdw = 80.0f;
    segmented.segmentblendwidthw = 20.0f;
    ChassisPowerLimiter segmented_limiter{segmented};
    const float p_low = segmented_limiter.predictWheelPowerW(7000.0f, 1000.0f);
    const float p_mid = segmented_limiter.predictWheelPowerW(7000.0f, 2500.0f);
    const float p_high = segmented_limiter.predictWheelPowerW(7000.0f, 4000.0f);
    assert(std::isfinite(p_low) && std::isfinite(p_mid) && std::isfinite(p_high));
    assert(p_low < p_mid && p_mid < p_high);
    const auto segmented_limited = segmented_limiter.limit(
        {12000.0f, 12000.0f, 12000.0f, 12000.0f},
        {3000.0f, 3000.0f, 3000.0f, 3000.0f}, 100.0f);
    assert(segmented_limited.was_limited);
    assert(segmented_limited.predictedlimitedpower_w <= 100.001f);

    // With 1 W per command unit, unequal wheel loads share one weight.
    MotorPowerModelParams exact{};
    exact.ktorquerpm = 1.0f;
    exact.ki2 = exact.highki2 = exact.kw2 = 0.0f;
    exact.highkw2 = 10.0f;
    ChassisPowerLimiter shared{exact};
    const std::array<float, 4> ones{1, 1, 1, 1};
    assert(shared.limit({50, 10, 10, 10}, ones, 200).predictedinitialpower_w == 80);
    assert(shared.limit({60, 10, 10, 10}, ones, 200).predictedinitialpower_w == 110);
    assert(shared.limit({70, 10, 10, 10}, ones, 200).predictedinitialpower_w == 140);
    const auto coupled = shared.limit({70, 10, 10, 10}, ones, 95);
    assert(coupled.predictedlimitedpower_w <= 95 && coupled.predictedlimitedpower_w > 94.99f);
    assert(shared.limit({70, 20, 20, -20}, ones, 200).predictedinitialpower_w == 125);

    MotorPowerModelParams difficult{};
    difficult.cidlew = 100.0f;
    ChassisPowerLimiter difficult_limiter{difficult};
    const auto no_root = difficult_limiter.limit(low, rpm, 1.0f);
    for (const float current : no_root.limitedrawcurrent)
        assert(std::isfinite(current));

    std::cout << "SC3 ChassisPowerLimiter tests passed\n";
}
