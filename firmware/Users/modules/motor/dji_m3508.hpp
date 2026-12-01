#pragma once

#include "motor_base.hpp"
#include <one/PID/PidController.hpp>
#include <array>

namespace motor {

enum class C620Error : uint8_t {
    Ok = 0, EepromFail = 1, OverVoltage = 2, PhaseLost = 3, EncoderLost = 4,
    OverTemp180 = 5, CalibFail = 7, OverHeat125 = 8,
};

struct DjiM3508Config {
    uint8_t esc_id{1}; // 1..8; feedback ID is 0x200 + esc_id.
    float gear_ratio{3591.0f / 187.0f}; // P19 gearbox; use 1 for a bare rotor.
    float torque_constant_nm_per_a{0.3f};
    one::pid::PidParams<float> vel_pid{
        .Kp = 0.5f, .Ki = 0.0f, .Kd = 0.0f, .MaxOutput = 10.0f,
        .Deadband = 0.0f, .IntegralLimit = 5.0f,
    };
};

// Kept trivial for SeqBuf, which value-initializes all fields to zero.
struct DjiM3508ExtendedFeedback {
    int64_t total_ticks; // Unwrapped rotor angle, 8192 ticks/revolution.
    uint16_t raw_angle;
    int16_t rotor_rpm;
    int16_t raw_current; // -16384..16384 corresponds to -20..20 A.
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
    // Rebase output position at the latest sample (or the first, if not yet received).
    // Extended feedback always retains the unshifted rotor ticks.
    void resetZero(float position_rad = 0.0f);

    bool enable() override;
    // Stage zero immediately; flush before tearing down a running group.
    bool disable() override;
    [[nodiscard]] bool isEnabled() const;
    // Stage this ESC's current only. Flush once after updating all ESCs for a cycle.
    void setCurrentRaw(int16_t raw);
    void setCurrentA(float amps);
    bool setSpeedRadPerSec(float speed_rad_s) override;
    void updateVelocityControl(float dt_s);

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

} // namespace motor
