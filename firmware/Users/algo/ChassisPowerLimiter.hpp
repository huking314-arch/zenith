#pragma once

#include <array>

namespace zenith::power {

// All current inputs and outputs use the C620 raw command unit. Speed is the
// rotor speed reported by the C620 in rpm. Power is watts. cidlew and the
// speed-squared term form a non-zero model floor. A total limit below the
// four-wheel floor cannot be met physically, so limit() outputs zero current
// and reports the model-predicted floor.
//
// SC5 实车拟合值（v3 + 高转速采集 sc5_rpm + 高功率 150b/high2，见
// firmware/docs/SC5_功率模型测绘.md 与 tools/sc5_regression.py）：
//   低段 <80 W：ki2=8.9401e-9, kw2=1.5511e-7, cidlew=0
//   高段 >=100 W：highkw2=7.8924e-7（ki2/cidlew 与低段相同）
//   80~100 W 线性混合（segmentthresholdw / segmentblendwidthw）
//   回归验证（lag=1，100 帧窗口）：A/A2/B/C/C2 全部 2.2~4.7 W；
//   v3 低速参考集 7.11 W（测量问题，非验收批次）
// ⚠ 超电上报的 DATA[3]（电机功率）在低功率段明显偏低（实测 2000 rpm 时
//   chassis ~12.7 W 而 motor ~0.8 W），本轮参数拟合受该测量问题影响。
//   电机侧功率 4~78 W 为已验证区间；更高区间依赖 outer 慢速外环兜底。
struct MotorPowerModelParams {
    float ktorquerpm{1.99688994e-6f};
    float ki2{8.9401e-9f};
    float kw2{1.5511e-7f};
    float cidlew{0.0f};
    // Optional continuous high-power calibration. Defaults equal the base
    // model, so existing configurations retain identical behavior.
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
