#include "chassis_cmd.hpp"

#include "main.h"

#include <atomic>
#include <cmath>

namespace chassis_cmd
{
    namespace
    {
        // Written and read from different tasks, so every field is its own
        // atomic. Value is kept in milli-units to avoid a float in the atomic.
        std::atomic<std::uint8_t> g_mode{static_cast<std::uint8_t>(Mode::off)};
        std::atomic<std::uint8_t> g_wheel{0};
        std::atomic<std::int32_t> g_milli{0};
        std::array<std::atomic<std::int32_t>, 4> g_values{};
        std::atomic<std::uint8_t> g_mask{0};
        std::atomic<std::uint32_t> g_expire_ms{0};
        std::atomic<bool> g_continuous{false};
        std::atomic<bool> g_estop{false};
        // 台架模式：为真时 chassis_remote::step() 让路，bench 命令直接生效
        std::atomic<bool> g_bench_override{false};
        // SC6：DATA[2] 跟随裁判上限（只降不升），默认打开
        std::atomic<bool> g_ref_limit_enabled{true};
        std::atomic<std::uint16_t> g_ref_sim_w{0};   // ref_sim 模拟裁判上限
        std::atomic<bool> g_gain_pending{false};


        std::atomic<bool> g_yaw_enabled{false};
        std::atomic<std::int32_t> g_yaw_kp{2000};
        std::atomic<std::int32_t> g_yaw_kd{50};
        std::atomic<std::int32_t> g_yaw_max{1500};
        std::atomic<std::int32_t> g_yaw_deadband{150};
        std::atomic<bool> g_yaw_pending{false};
        std::atomic<std::uint8_t> g_gain_wheel{0xFF};
        std::atomic<std::int32_t> g_gain_kp{0};
        std::atomic<std::int32_t> g_gain_ki{0};
        std::atomic<std::int32_t> g_gain_kd{0};
        std::atomic<std::uint8_t> g_gain_loop{0};
        std::atomic<bool> g_loop_pending{false};
        std::atomic<std::uint8_t> g_loop_mode{0};
        std::atomic<bool> g_shape_pending{false};
        std::atomic<std::uint8_t> g_shape_wheel{0xFF};
        std::atomic<std::int32_t> g_shape_deadband{0};
        std::atomic<std::int32_t> g_shape_slew{0};
        std::atomic<bool> g_limits_pending{false};
        std::atomic<std::uint8_t> g_limits_wheel{0xFF};
        std::atomic<std::int32_t> g_limits_integral{5000};
        std::atomic<std::int32_t> g_limits_max{10000};

        std::int32_t toMilli(const float value)
        {
            if (!std::isfinite(value))
                return 0;
            const float scaled = value * 1000.0f;
            if (scaled > 2.0e9f || scaled < -2.0e9f)
                return 0;
            return static_cast<std::int32_t>(scaled);
        }

        float fromMilli(const std::int32_t value)
        {
            return static_cast<float>(value) * 0.001f;
        }
    }

    void arm(const std::uint8_t wheel, const float value, const Mode mode, const std::uint32_t hold_ms)
    {
        if (wheel > 3 || mode == Mode::off)
            return;
        if (g_estop.load(std::memory_order_acquire))
            return; // latched: refuse new motion until the operator clears it

        const std::uint32_t clamped = hold_ms > kMaxHoldMs ? kMaxHoldMs : hold_ms;
        if (clamped == 0)
            return;

        // Disarm first so the task never sees a half-updated request.
        g_mode.store(static_cast<std::uint8_t>(Mode::off), std::memory_order_release);
        g_wheel.store(wheel, std::memory_order_relaxed);
        g_milli.store(toMilli(value), std::memory_order_relaxed);
        g_values[wheel].store(toMilli(value), std::memory_order_relaxed);
        g_mask.store(static_cast<std::uint8_t>(1U << wheel), std::memory_order_relaxed);
        g_expire_ms.store(HAL_GetTick() + clamped, std::memory_order_relaxed);
        g_continuous.store(false, std::memory_order_relaxed);
        g_mode.store(static_cast<std::uint8_t>(mode), std::memory_order_release);
    }

    void armContinuousCurrent(const std::uint8_t wheel, const float current_a)
    {
        if (wheel > 3 || g_estop.load(std::memory_order_acquire))
            return;
        g_mode.store(static_cast<std::uint8_t>(Mode::off), std::memory_order_release);
        g_wheel.store(wheel, std::memory_order_relaxed);
        g_milli.store(toMilli(current_a), std::memory_order_relaxed);
        g_values[wheel].store(toMilli(current_a), std::memory_order_relaxed);
        g_mask.store(static_cast<std::uint8_t>(1U << wheel), std::memory_order_relaxed);
        g_expire_ms.store(0, std::memory_order_relaxed);
        g_continuous.store(true, std::memory_order_relaxed);
        g_mode.store(static_cast<std::uint8_t>(Mode::current_a), std::memory_order_release);
    }

    void armContinuousSpeed(const std::uint8_t wheel, const float speed_rad_s)
    {
        if (wheel > 3 || !std::isfinite(speed_rad_s) || g_estop.load(std::memory_order_acquire))
            return;
        g_mode.store(static_cast<std::uint8_t>(Mode::off), std::memory_order_release);
        g_wheel.store(wheel, std::memory_order_relaxed);
        g_milli.store(toMilli(speed_rad_s), std::memory_order_relaxed);
        g_values[wheel].store(toMilli(speed_rad_s), std::memory_order_relaxed);
        g_mask.store(static_cast<std::uint8_t>(1U << wheel), std::memory_order_relaxed);
        g_expire_ms.store(0, std::memory_order_relaxed);
        g_continuous.store(true, std::memory_order_relaxed);
        g_mode.store(static_cast<std::uint8_t>(Mode::speed_rad_s), std::memory_order_release);
    }

    void armContinuousAllSpeed(const std::array<float, 4>& speed_rad_s)
    {
        if (g_estop.load(std::memory_order_acquire))
            return;
        for (const float v : speed_rad_s)
        {
            if (!std::isfinite(v))
                return;
        }

        g_mode.store(static_cast<std::uint8_t>(Mode::off), std::memory_order_release);
        g_wheel.store(0, std::memory_order_relaxed);
        g_milli.store(toMilli(speed_rad_s[0]), std::memory_order_relaxed);
        for (std::size_t k = 0; k < speed_rad_s.size(); ++k)
            g_values[k].store(toMilli(speed_rad_s[k]), std::memory_order_relaxed);
        g_mask.store(0x0FU, std::memory_order_relaxed);
        g_expire_ms.store(0, std::memory_order_relaxed);
        g_continuous.store(true, std::memory_order_relaxed);
        g_mode.store(static_cast<std::uint8_t>(Mode::speed_rad_s), std::memory_order_release);
    }

    void armContinuousTwist(const float vx, const float vy, const float wz)
    {
        if (!std::isfinite(vx) || !std::isfinite(vy) || !std::isfinite(wz))
            return;
        if (g_estop.load(std::memory_order_acquire))
            return;

        g_mode.store(static_cast<std::uint8_t>(Mode::off), std::memory_order_release);
        g_wheel.store(0, std::memory_order_relaxed);
        g_milli.store(toMilli(vx), std::memory_order_relaxed);
        g_values[0].store(toMilli(vx), std::memory_order_relaxed);
        g_values[1].store(toMilli(vy), std::memory_order_relaxed);
        g_values[2].store(toMilli(wz), std::memory_order_relaxed);
        g_values[3].store(0, std::memory_order_relaxed);
        g_mask.store(0x0FU, std::memory_order_relaxed);
        g_expire_ms.store(0, std::memory_order_relaxed);
        g_continuous.store(true, std::memory_order_relaxed);
        g_mode.store(static_cast<std::uint8_t>(Mode::twist), std::memory_order_release);
    }

    void setYaw(const YawTuning& tuning)
    {
        g_yaw_pending.store(false, std::memory_order_release);
        g_yaw_enabled.store(tuning.enable, std::memory_order_relaxed);
        g_yaw_kp.store(toMilli(tuning.kp), std::memory_order_relaxed);
        g_yaw_kd.store(toMilli(tuning.kd), std::memory_order_relaxed);
        g_yaw_max.store(toMilli(tuning.max_comp_rad_s), std::memory_order_relaxed);
        g_yaw_deadband.store(toMilli(tuning.cmd_deadband_rad_s), std::memory_order_relaxed);
        g_yaw_pending.store(true, std::memory_order_release);
    }

    bool takeYaw(YawTuning& tuning)
    {
        if (!g_yaw_pending.load(std::memory_order_acquire))
            return false;
        tuning = yaw();
        g_yaw_pending.store(false, std::memory_order_release);
        return true;
    }

    YawTuning yaw()
    {
        YawTuning t{};
        t.enable = g_yaw_enabled.load(std::memory_order_relaxed);
        t.kp = fromMilli(g_yaw_kp.load(std::memory_order_relaxed));
        t.kd = fromMilli(g_yaw_kd.load(std::memory_order_relaxed));
        t.max_comp_rad_s = fromMilli(g_yaw_max.load(std::memory_order_relaxed));
        t.cmd_deadband_rad_s = fromMilli(g_yaw_deadband.load(std::memory_order_relaxed));
        return t;
    }

    bool yawEnabled()
    {
        return g_yaw_enabled.load(std::memory_order_relaxed);
    }
    void release()
    {
        g_mode.store(static_cast<std::uint8_t>(Mode::off), std::memory_order_release);
    }

    Request poll()
    {
        const auto raw_mode = g_mode.load(std::memory_order_acquire);
        if (raw_mode == static_cast<std::uint8_t>(Mode::off))
            return {};

        const std::uint32_t expire = g_expire_ms.load(std::memory_order_relaxed);
        const bool continuous = g_continuous.load(std::memory_order_relaxed);
        if (!continuous && static_cast<std::int32_t>(HAL_GetTick() - expire) >= 0)
        {
            release();
            return {};
        }

        Request request;
        request.mode = static_cast<Mode>(raw_mode);
        request.wheel = g_wheel.load(std::memory_order_relaxed);
        request.mask = g_mask.load(std::memory_order_relaxed);
        for (std::size_t k = 0; k < request.values.size(); ++k)
            request.values[k] = static_cast<float>(g_values[k].load(std::memory_order_relaxed)) * 0.001f;
        request.value = static_cast<float>(g_milli.load(std::memory_order_relaxed)) * 0.001f;
        request.expire_ms = expire;
        request.continuous = continuous;
        return request;
    }

    bool active()
    {
        return poll().mode != Mode::off;
    }

    void emergencyStop()
    {
        release();
        g_estop.store(true, std::memory_order_release);
    }

    void clearEmergencyStop()
    {
        g_estop.store(false, std::memory_order_release);
    }

    bool isEmergencyStopped()
    {
        return g_estop.load(std::memory_order_acquire);
    }

    // ---- 台架模式 ----------------------------------------------------------
    // 遥控在线时 chassis_remote::step() 会接管整个控制周期（bench 命令永远
    // 轮不到执行）。台架实验（堵转/空转电流扫描）需要绕过它，所以给一个显式
    // 开关：打开后 step() 直接返回 false，让 chassis_task 走 bench 分支。
    // 默认关闭；忘记关掉时也只是回到正常遥控控制。
    void setBenchOverride(const bool on)
    {
        release();
        g_bench_override.store(on, std::memory_order_release);
    }

    bool benchOverride()
    {
        return g_bench_override.load(std::memory_order_acquire);
    }

    // ---- 裁判功率上限同步守卫（SC6）----------------------------------------
    // 打开后 DATA[2] 跟随 min(裁判下发值, 本队硬上限)，只降不升。默认打开：
    // 裁判下发 80 W 时行为与手动 50 W 完全一致，规则下调时才自动收紧。
    void setRefLimitEnabled(const bool on)
    {
        g_ref_limit_enabled.store(on, std::memory_order_release);
    }

    bool refLimitEnabled()
    {
        return g_ref_limit_enabled.load(std::memory_order_acquire);
    }

    // SC6 压测用的模拟裁判上限：0 = 关闭。非 0 时 chassis_task 的 DATA[2] 守卫
    // 忽略真实裁判值、改用该值（仍受本队硬上限 50 W 钳位）。
    void setRefSimW(const std::uint16_t watts)
    {
        g_ref_sim_w.store(watts, std::memory_order_release);
    }

    std::uint16_t refSimW()
    {
        return g_ref_sim_w.load(std::memory_order_acquire);
    }

    void setLoopMode(const std::uint8_t mode)
    {
        if (mode > 3)
            return;
        g_loop_mode.store(mode, std::memory_order_relaxed);
        g_loop_pending.store(true, std::memory_order_release);
    }

    bool takeLoopMode(std::uint8_t& mode)
    {
        if (!g_loop_pending.load(std::memory_order_acquire))
            return false;
        mode = g_loop_mode.load(std::memory_order_relaxed);
        g_loop_pending.store(false, std::memory_order_release);
        return true;
    }

    std::uint8_t loopMode()
    {
        return g_loop_mode.load(std::memory_order_relaxed);
    }

    const char* loopModeName()
    {
        switch (loopMode())
        {
        case 2: return "speed -> current";
        default: return "speed only";
        }
    }

    void setGains(const Loop loop, const std::uint8_t wheel, const float kp, const float ki, const float kd)
    {
        // Publish the values first, then raise the flag so the task never reads a
        // half-written set of gains.
        g_gain_pending.store(false, std::memory_order_release);
        g_gain_loop.store(static_cast<std::uint8_t>(loop), std::memory_order_relaxed);
        g_gain_wheel.store(wheel, std::memory_order_relaxed);
        g_gain_kp.store(toMilli(kp), std::memory_order_relaxed);
        g_gain_ki.store(toMilli(ki), std::memory_order_relaxed);
        g_gain_kd.store(toMilli(kd), std::memory_order_relaxed);
        g_gain_pending.store(true, std::memory_order_release);
    }

    bool takeGains(Gains& out)
    {
        if (!g_gain_pending.load(std::memory_order_acquire))
            return false;
        out.loop = static_cast<Loop>(g_gain_loop.load(std::memory_order_relaxed));
        out.wheel = g_gain_wheel.load(std::memory_order_relaxed);
        out.kp = static_cast<float>(g_gain_kp.load(std::memory_order_relaxed)) * 0.001f;
        out.ki = static_cast<float>(g_gain_ki.load(std::memory_order_relaxed)) * 0.001f;
        out.kd = static_cast<float>(g_gain_kd.load(std::memory_order_relaxed)) * 0.001f;
        g_gain_pending.store(false, std::memory_order_release);
        return true;
    }
    void setLimits(const std::uint8_t wheel, const float integral_limit, const float max_output)
    {
        g_limits_pending.store(false, std::memory_order_release);
        g_limits_wheel.store(wheel, std::memory_order_relaxed);
        g_limits_integral.store(toMilli(integral_limit), std::memory_order_relaxed);
        g_limits_max.store(toMilli(max_output), std::memory_order_relaxed);
        g_limits_pending.store(true, std::memory_order_release);
    }

    bool takeLimits(Limits& out)
    {
        if (!g_limits_pending.load(std::memory_order_acquire))
            return false;
        out.wheel = g_limits_wheel.load(std::memory_order_relaxed);
        out.integral_limit = static_cast<float>(g_limits_integral.load(std::memory_order_relaxed)) * 0.001f;
        out.max_output = static_cast<float>(g_limits_max.load(std::memory_order_relaxed)) * 0.001f;
        g_limits_pending.store(false, std::memory_order_release);
        return true;
    }
}
namespace chassis_cmd
{
    namespace
    {
        std::atomic<bool> g_wheel_hold{false};
        // 默认值来自 chassis_def::kPosHoldDefaultOn
        std::atomic<bool> g_pos_hold{chassis_def::kPosHoldDefaultOn};
        // 航向补偿是否跟随档位（S 档开）。关掉后由 yaw_switch 手动决定。
        std::atomic<bool> g_yaw_follow{true};
        // 报警声总开关（buzzer on|off）
        std::atomic<bool> g_alarm_sound{true};
        // 蜂鸣来源诊断
        std::atomic<std::uint8_t>  g_alarm_src{0};
        std::atomic<std::uint32_t> g_alarm_pushes{0};
    }

    void noteAlarmSource(std::uint8_t source)
    {
        g_alarm_src.store(source, std::memory_order_relaxed);
        g_alarm_pushes.fetch_add(1U, std::memory_order_relaxed);
    }

    std::uint8_t lastAlarmSource()
    {
        return g_alarm_src.load(std::memory_order_relaxed);
    }

    std::uint32_t alarmPushCount()
    {
        return g_alarm_pushes.load(std::memory_order_relaxed);
    }

    const char* alarmSourceName(std::uint8_t source)
    {
        switch (source)
        {
        case 1: return "fault";
        case 2: return "supercap";
        case 3: return "melody";
        case 4: return "shell";
        default: return "none";
        }
    }

    void setAlarmSound(bool on)
    {
        g_alarm_sound.store(on, std::memory_order_relaxed);
    }

    bool alarmSound()
    {
        return g_alarm_sound.load(std::memory_order_relaxed);
    }

    void setWheelHold(bool on)
    {
        g_wheel_hold.store(on, std::memory_order_relaxed);
    }

    bool wheelHold()
    {
        return g_wheel_hold.load(std::memory_order_relaxed);
    }

    void setPosHold(bool on)
    {
        g_pos_hold.store(on, std::memory_order_relaxed);
    }

    bool posHold()
    {
        return g_pos_hold.load(std::memory_order_relaxed);
    }

    void setYawFollow(bool on)
    {
        g_yaw_follow.store(on, std::memory_order_relaxed);
    }

    bool yawFollow()
    {
        return g_yaw_follow.load(std::memory_order_relaxed);
    }

    namespace
    {
        // Single-core MCU: keep the snapshot and pending bit indivisible.
        struct SpinGuard {
            const std::uint32_t primask = __get_PRIMASK();
            SpinGuard() { __disable_irq(); }
            ~SpinGuard() { __set_PRIMASK(primask); }
        };
        SpinTuning        g_spin{};
        std::atomic<bool> g_spin_pending{false};
    }

    void setSpin(const SpinTuning& tuning)
    {
        SpinGuard guard;
        g_spin = tuning;
        g_spin_pending.store(true, std::memory_order_release);
    }

    bool takeSpin(SpinTuning& tuning)
    {
        SpinGuard guard;
        if (!g_spin_pending.exchange(false, std::memory_order_acquire))
            return false;
        tuning = g_spin;
        return true;
    }

    SpinTuning spin()
    {
        SpinGuard guard;
        return g_spin;
    }
}
