#ifndef ZENITH_chassis_cmd_HPP
#define ZENITH_chassis_cmd_HPP

#include <cstdint>
#include <array>

#include "chassis_def.hpp"

// Control channel for the chassis motor bus.
//
// The chassis task owns the four M3508 objects and writes their current slots
// every millisecond, so a shell command cannot drive a wheel directly: it would
// be overwritten within one control period. This module only carries a small
// request that the task polls once per cycle and applies instead of the normal
// zero output.
//
// Speed requests expire; current requests may be held until release() or
// emergencyStop() is called.
namespace chassis_cmd
{
    // Longest hold a caller may request, in milliseconds.
    constexpr std::uint32_t kMaxHoldMs = 5000;

    enum class Mode : std::uint8_t
    {
        off = 0,
        current_a = 1,   // value is amps on the C620, clamped by the driver to +-20 A
        speed_rad_s = 2, // value is output-shaft rad/s (gearbox ratio already applied)
        twist = 4,       // values[0..2] are vx m/s, vy m/s, wz rad/s (body frame)
        // 登岛用：让单电机相对转一个角度。value 是要转的弧度（正=正方向），
        // 由 chassis_task 里的位置环驱动 ESC1，转到位后自动停。
        wall_flip = 5,
    };

    struct Request
    {
        Mode mode{Mode::off};
        std::uint8_t wheel{0};  // 0..3, the "primary" wheel (for display/logging)
        std::uint8_t mask{0};   // one bit per wheel; a wheel outside the mask is off
        float value{0.0f};      // value for the primary wheel
        std::array<float, 4> values{}; // per-wheel target (used when mask has >1 bit)
        std::uint32_t expire_ms{0};
        bool continuous{false};

        [[nodiscard]] bool drives(const std::uint8_t index) const
        {
            return (mask & (1U << index)) != 0;
        }
    };

    // Arm a request. hold_ms is clamped to kMaxHoldMs. Overwrites any previous
    // request and resets the driver state of the target wheel on the next cycle.
    void arm(std::uint8_t wheel, float value, Mode mode, std::uint32_t hold_ms);
    // Hold a current request until release(), another request, or emergencyStop().
    void armContinuousCurrent(std::uint8_t wheel, float current_a);
    // Hold a velocity request until release() or emergencyStop() is called.
    void armContinuousSpeed(std::uint8_t wheel, float speed_rad_s);

    // Hold a speed target for all four wheels at once (chassis-level command such
    // as "drive forward" or the output of the mecanum inverse kinematics).
    void armContinuousAllSpeed(const std::array<float, 4>& speed_rad_s);

    // Body-frame velocity request: vx forward (m/s), vy left (m/s), wz CCW
    // (rad/s). The task converts it with the mecanum inverse kinematics.
    void armContinuousTwist(float vx, float vy, float wz);

    // Which control chain the chassis task asks the driver to run.
    // 0 = speed only, 2 = speed -> current.
    void setLoopMode(std::uint8_t mode);
    [[nodiscard]] bool takeLoopMode(std::uint8_t& mode);
    [[nodiscard]] std::uint8_t loopMode();
    [[nodiscard]] const char* loopModeName();

    // Drop the active request immediately; the task stops driving on its next
    // cycle. Safe to call from any task context.
    void release();

    // Latched emergency stop. While set the chassis task ignores both the boot
    // sequence and any request, and keeps every wheel disabled. Only an explicit
    // clearEmergencyStop() (or a board reset) re-arms the drive path.
    void emergencyStop();
    void clearEmergencyStop();
    [[nodiscard]] bool isEmergencyStopped();

    // 台架模式：打开后 chassis_remote::step() 直接让路，让 bench 命令
    // （motor / motor_vel / motor_stop）在遥控在线时也能生效。
    // 用于 SC5 堵转/空转电流扫描等台架实验。默认关闭。
    void setBenchOverride(bool on);
    [[nodiscard]] bool benchOverride();

    // SC6：DATA[2] 跟随裁判上限（只降不升，min(裁判, 本队硬上限)）。
    // 默认打开。关闭后 DATA[2] 完全由 cap_set 手动控制。
    void setRefLimitEnabled(bool on);
    [[nodiscard]] bool refLimitEnabled();

    // SC6 压测：模拟裁判上限（0 = 关闭）。非 0 时 DATA[2] 守卫改用该值。
    void setRefSimW(std::uint16_t watts);
    [[nodiscard]] std::uint16_t refSimW();

    // Runtime velocity-PID gains, applied by the chassis task to the driver.
    // wheel: 0..3 selects one ESC, kAllWheels applies to the whole group.
    constexpr std::uint8_t kAllWheels = 0xFF;

    // Which loop a gain set belongs to. Names match the shell commands.
    enum class Loop : std::uint8_t
    {
        speed = 0,
        current = 2,
    };

    struct Gains
    {
        Loop loop{Loop::speed};
        std::uint8_t wheel{kAllWheels};
        float kp{0.0f};
        float ki{0.0f};
        float kd{0.0f};
    };

    void setGains(Loop loop, std::uint8_t wheel, float kp, float ki, float kd);

    // True once after a change; the task applies and the pending flag clears.
    [[nodiscard]] bool takeGains(Gains& out);
    // Velocity-loop limits forwarded to the driver.
    struct Limits
    {
        std::uint8_t wheel{kAllWheels};
        float integral_limit{5.0f};
        float max_output{10.0f};
    };

    void setLimits(std::uint8_t wheel, float integral_limit, float max_output);
    [[nodiscard]] bool takeLimits(Limits& out);

    // Read what the task should apply now. Returns Mode::off when idle, and
    // clears the request when it has expired.
    // ---------------------------------------------------------- Yaw 航向补偿
    // 与增益类似：Shell 先写参数再置 pending，底盘任务下一个周期取走。
    struct YawTuning
    {
        bool enable{false};
        float kp{2.0f};
        float kd{0.05f};
        float max_comp_rad_s{1.5f};
        float cmd_deadband_rad_s{0.15f};
    };

    void setYaw(const YawTuning& tuning);
    // True once after a change, so the task can apply and log it.
    [[nodiscard]] bool takeYaw(YawTuning& tuning);

    // 单轮角度保持开关（B 方案）：外壳命令 wheelhold on|off 写，底盘任务读。
    void setWheelHold(bool on);
    [[nodiscard]] bool wheelHold();

    // 位置保持开关（poshold on|off）
    void setPosHold(bool on);
    [[nodiscard]] bool posHold();

    // 报警声总开关（buzzer on|off，默认 ON）。只静音蜂鸣，保护动作不受影响。
    void setAlarmSound(bool on);
    [[nodiscard]] bool alarmSound();

    // 蜂鸣来源诊断：哪个模块最后一次往蜂鸣队列塞了命令、一共塞了多少次。
    // 1 = fault 2 = supercap 3 = melody(遥控) 4 = shell
    void noteAlarmSource(std::uint8_t source);
    [[nodiscard]] std::uint8_t lastAlarmSource();
    [[nodiscard]] std::uint32_t alarmPushCount();
    [[nodiscard]] const char* alarmSourceName(std::uint8_t source);

    // 航向补偿是否跟随档位（默认 ON：只有 S 档自动开）。关掉后由 yaw_switch 决定
    void setYawFollow(bool on);
    [[nodiscard]] bool yawFollow();

    // ------------------------------------------------- 小陀螺波形
    // 0 恒速 / 1 纯正弦（ω 过零）/ 2 偏置正弦（不过零）
    enum class SpinWave : std::uint8_t
    {
        constant = 0,
        sine     = 1,
        bias     = 2,
        fusion   = 3,
    };

    struct SpinTuning
    {
        SpinWave wave{static_cast<SpinWave>(chassis_def::kSpinWaveDefault)};
        float rate_rad_s{chassis_def::kSpinRateRadS};   // 恒速值 / bias 的直流分量
        float amp_rad_s{chassis_def::kSpinSineAmpRadS};
        float freq_hz{chassis_def::kSpinSineFreqHz};
        float fusion_scale{1.0f};
    };

    void setSpin(const SpinTuning& tuning);
    // True once after a change; the chassis task applies and the pending flag clears.
    [[nodiscard]] bool takeSpin(SpinTuning& tuning);
    [[nodiscard]] SpinTuning spin();
    [[nodiscard]] YawTuning yaw();
    [[nodiscard]] bool yawEnabled();
    [[nodiscard]] Request poll();

    // True while an unexpired request is armed.
    [[nodiscard]] bool active();
}

#endif //ZENITH_chassis_cmd_HPP
