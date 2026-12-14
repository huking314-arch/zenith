#pragma once

#include <array>

namespace zenith::power {

// All current inputs and outputs use the C620 raw command unit. Speed is the
// rotor speed reported by the C620 in rpm. Power is watts. cidlew and the
// speed-squared term form a non-zero model floor. A total limit below the
// four-wheel floor cannot be met physically, so limit() outputs zero current
// and reports the model-predicted floor.
//
// SC5 实车拟合值（v3 采集：98 Hz、4421 有效样本、4~78 W，见
// firmware/docs/SC5_功率模型测绘.md）：
//   验证集（时间切分 25%）100 帧窗口 RMSE 3.79 W / MAE 3.52 W / bias +3.55 W
//   ki2/kw2/C_total 全为正；等效 R = 0.0093 ohm（低于型号 0.06，铜损被
//   kw2 项部分吸收）
// ⚠ 适用范围：电机侧功率 4~78 W（本车电池 50 W 限功下的实际工作区间）。
//   >80 W（如开加速档）未经验证，外出该区间请依赖 outer 慢速外环兜底。
struct MotorPowerModelParams {
    float ktorquerpm{1.99688994e-6f};
    float ki2{5.5169e-8f};
    float kw2{3.5757e-8f};
    float cidlew{0.05f};
    // Optional continuous high-power calibration. Defaults equal the base
    // model, so existing configurations retain identical behavior.
    float highki2{5.5169e-8f};
    float highkw2{6.421591e-7f};
    float highcidlew{0.05f};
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

    [[nodiscard]] float predictWheelPowerW(float raw_current,
                                           float rotor_rpm) const;
    [[nodiscard]] PowerLimitResult limit(
        const std::array<float, 4>& command_raw,
        const std::array<float, 4>& rotor_rpm,
        float max_total_power_w) const;

private:
    [[nodiscard]] float clampCurrent(float raw_current) const;
    [[nodiscard]] float solveCurrent(float rotor_rpm,
                                     float target_power_w,
                                     float preferred_current) const;

    MotorPowerModelParams m_params;
};

} // namespace zenith::power
