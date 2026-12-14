#pragma once

#include <array>

namespace zenith::power {

// All current inputs and outputs use the C620 raw command unit. Speed is the
// rotor speed reported by the C620 in rpm. Power is watts. cidlew and the
// speed-squared term form a non-zero model floor. A total limit below the
// four-wheel floor cannot be met physically, so limit() outputs zero current
// and reports the model-predicted floor.
//
// SC5 实车拟合值（落地工况，见 firmware/docs/SC5_功率模型测绘.md）：
//   ki2  → 等效绕组电阻 R = 0.0600 Ω，与 M3508 规格 0.06 Ω 吻合
//   kw2  → 吸收 ESC 效率损耗（比台架空转值大），保证不低估
//   cidlew → 落地静止实测 0.7~2.9 W 总，取 0.18 W/轮（拟合值）
// 台架交叉验证（空转滑行 / 堵转扫描）记录在同一文档里。
struct MotorPowerModelParams {
    float ktorquerpm{1.99688994e-6f};
    float ki2{1.787858714e-7f};
    float kw2{7.106088859e-7f};
    float cidlew{0.1783498f};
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
