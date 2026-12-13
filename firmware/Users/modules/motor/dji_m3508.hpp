#pragma once

#include "motor_base.hpp"
#include <one/PID/PidController.hpp>
#include <array>

namespace motor {

// C620 raw ↔ ampere 换算常数，功率限制器也需要用。
// 20 A 满量程 / 16384 count，双向均适用（±16384 ↔ ±20 A）。
inline constexpr float kC620AmpsPerCount = 20.0f / 16384.0f;

enum class C620Error : uint8_t {
    Ok = 0, EepromFail = 1, OverVoltage = 2, PhaseLost = 3, EncoderLost = 4,
    OverTemp180 = 5, CalibFail = 7, OverHeat125 = 8,
};

enum class LoopMode : uint8_t {
    speed_only = 0,
    speed_current = 2,// speed PID -> current PID (closes on C620 ammeter) -> command
};

struct DjiM3508Config {
    uint8_t esc_id{1};
    float gear_ratio{3591.0f / 187.0f};
    float torque_constant_nm_per_a{0.3f};
    one::pid::PidParams<float> vel_pid{
        .Kp = 0.5f, .Ki = 0.0f, .Kd = 0.0f, .MaxOutput = 10.0f,
        .Deadband = 0.0f, .IntegralLimit = 5.0f,
    };
};

struct DjiM3508ExtendedFeedback {
    int64_t total_ticks;
    uint16_t raw_angle;
    int16_t rotor_rpm;
    int16_t raw_current;
    uint8_t temperature_c;
    C620Error error;
};

class DjiM3508Motor final : public MotorBase {
public:
    explicit DjiM3508Motor(FDCAN_HandleTypeDef* handle, const DjiM3508Config& config = {});
    ~DjiM3508Motor() override;

    void onCanRx(const uint8_t* data, uint32_t len) override;
    [[nodiscard]] DjiM3508ExtendedFeedback extendedFeedback();
    [[nodiscard]] const char* statusStr() const override;
    void resetZero(float position_rad = 0.0f);

    bool enable() override;
    bool disable() override;
    [[nodiscard]] bool isEnabled() const;
    void setCurrentRaw(int16_t raw);
    void setCurrentA(float amps);
    bool setSpeedRadPerSec(float speed_rad_s) override;
    void updateVelocityControl(float dt_s);

    void setVelocityGains(float kp, float ki, float kd);

    void setVelocityLimits(float integral_limit, float max_output);
    [[nodiscard]] float velocityKp() const { return m_velocity_pid.Kp; }
    [[nodiscard]] float velocityKi() const { return m_velocity_pid.Ki; }
    [[nodiscard]] float velocityKd() const { return m_velocity_pid.Kd; }
    [[nodiscard]] float velocityIntegralLimit() const { return m_velocity_pid.IntegralLimitVal; }
    [[nodiscard]] float velocityMaxOutput() const { return m_velocity_pid.MaxOutputVal; }

    void setLoopMode(LoopMode mode);
    [[nodiscard]] LoopMode loopMode() const { return m_loop_mode; }

    void setCurrentGains(float kp, float ki, float kd);

    void updateControl(float dt_s);

    // ---- SC4 功率限制器接口 --------------------------------------------------
    // 只跑速度环 PID，不写发送槽。使用**当前已设定**的钳位（由 applyVelocityCap 设置），
    // 因此调用顺序必须是：先 applyVelocityCap(允许电流) → 再 computeCurrentA()。
    // 这是"输出钳位"式 anti-windup：ITerm 仍会累到 IntegralLimitVal，
    // 不是 back-calculation。松限幅后若出现超调，再决定是否改 PID 实现。
    [[nodiscard]] float computeCurrentA(float dt_s, bool freeze_integral = false);

    // 把 MaxOutputVal 收紧到 |cap_a|，IntegralLimitVal 收紧到 min(基准积分限幅, |cap_a|)。
    // 不 reset、不动 ITerm。cap_a < 0 或非有限值 → 恢复两个基准值。
    void applyVelocityCap(float cap_a);

    // 只写发送槽，不运行 PID。调用方在功率裁剪后用裁剪后的电流调此方法。
    void commitCurrentA(float amps);

    // 速度环基准值（构造时由 vel_pid 设定，setVelocityLimits 会同步更新）。
    // 解除功率限制后需要恢复到这个值。
    [[nodiscard]] float velocityBaseMaxOutput() const { return m_base_max_output; }
    [[nodiscard]] float velocityBaseIntegralLimit() const { return m_base_integral_limit; }

    // 清速度环/电流环内部状态（积分、上次误差），用于目标为 0 时防残余蠕动
    void resetControl();

    static bool flushGroup(FDCAN_HandleTypeDef* handle, uint32_t tx_std_id);
    static bool flushBus(FDCAN_HandleTypeDef* handle);

private:
    using VelocityPid = one::pid::PidController<one::pid::Positional, float,
        one::pid::WithIntegralLimit, one::pid::WithDeadband, one::pid::WithOutputLimit>;
    struct Group {
        std::array<std::atomic<int16_t>, 4> slots{};
        std::atomic<uint8_t> registered{};
    };
    static Group* groupFor(FDCAN_HandleTypeDef* handle, uint32_t tx_std_id);

    Group* const m_group;
    const uint8_t m_slot;
    const float m_gear_ratio;
    const float m_torque_constant;
    VelocityPid m_velocity_pid;
    VelocityPid m_current_pid;
    float m_base_max_output{10.0f};        // 速度环基准 MaxOutput（applyVelocityCap 恢复用）
    float m_base_integral_limit{5.0f};     // 速度环基准积分限幅（必须与 MaxOutput 分开）
    LoopMode m_loop_mode{LoopMode::speed_only};
    std::atomic<bool> m_enabled{false};
    std::atomic<float> m_target_speed_rad_s{0.0f};

    SeqBuf<DjiM3508ExtendedFeedback> m_extended;
    uint16_t m_last_raw_angle{};
    bool m_has_angle{};
    int64_t m_total_ticks{};
    int64_t m_origin_ticks{};
    float m_origin_rad{};
    bool m_zero_on_first_sample{};
    void trackAngle(uint16_t raw_angle);
};

}
