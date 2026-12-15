#pragma once

#include <array>

namespace zenith::power {

// All current inputs and outputs use the C620 raw command unit. Speed is the
// rotor speed reported by the C620 in rpm. Power is watts. cidlew and the
// speed-squared term form a non-zero model floor. A total limit below the
// four-wheel floor cannot be met physically, so limit() outputs zero current
// and reports the model-predicted floor.
//
// SC5 selects a shared blend using the four-wheel low-model sum.
struct MotorPowerModelParams {
    float ktorquerpm{1.99688994e-6f};
    float ki2{8.9401e-9f};
    float kw2{1.5511e-7f};
    float cidlew{0.0f};
    // High-power calibration above the shared transition interval.
    float highki2{8.9401e-9f};
    float highkw2{7.8924e-7f};
    float highcidlew{0.0f};
    float segmentthresholdw{80.0f};
    float segmentblendwidthw{20.0f};
    float maxrawcurrent{16000.0f};
};

struct PowerLimitResult {
    std::array<float, 4> limitedrawcurrent{};
    float predictedinitialpower_w{};
    float predictedlimitedpower_w{};
    float scale_factor{1.0f};
    bool was_limited{};
};

class ChassisPowerLimiter {
public:
    explicit ChassisPowerLimiter(const MotorPowerModelParams& params = {});

    void setParams(const MotorPowerModelParams& params);
    [[nodiscard]] const MotorPowerModelParams& params() const { return m_params; }

    // Low-segment contribution only. Use limit() for the combined model.
    [[nodiscard]] float predictWheelPowerW(float raw_current,
                                           float rotor_rpm) const;
    [[nodiscard]] PowerLimitResult limit(
        const std::array<float, 4>& command_raw,
        const std::array<float, 4>& rotor_rpm,
        float max_total_power_w) const;

private:
    [[nodiscard]] float blendForTotal(float total) const;
    [[nodiscard]] float wheelAtBlend(float raw_current, float rotor_rpm,
                                     float base, float blend) const;
    [[nodiscard]] float clampCurrent(float raw_current) const;
    [[nodiscard]] float solveCurrent(float rotor_rpm,
                                     float target_power_w,
                                     float preferred_current) const;

    MotorPowerModelParams m_params;
};

} // namespace zenith::power
