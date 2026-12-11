#pragma once

#include "motor_base.hpp"
#include <one/PID/PidController.hpp>
#include <array>

namespace motor {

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

    // 清掉速度环/电流环内部状态（积分项、上一次误差）。
    // 用于「目标为 0 且已经停住」时清除残余积分，避免松手后残余电流推着车蠕动。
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
