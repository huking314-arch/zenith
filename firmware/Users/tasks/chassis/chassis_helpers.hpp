#pragma once
// 底盘任务内部共享的类型、常量和内联辅助函数。
// 仅供 chassis_task/ 目录下的 .cpp 文件包含，不对外暴露。

#include "chassis_def.hpp"
#include "MecanumSolver.hpp"
#include "dji_m3508.hpp"
#include "cmd_queue.hpp"
#include "logging.h"
#include <array>
#include <cstdint>
#include <cstdio>

// ---- 时间测量 ---------------------------------------------------------------

/// 返回距上次调用的秒数（DWT 周期计数器）。
/// 首次调用或结果超出范围时回落到 kPeriodS。
inline float measureDt()
{
    static std::uint32_t last = DWT->CYCCNT;
    static bool primed = false;
    const std::uint32_t now = DWT->CYCCNT;

    if (!primed)
    {
        primed = true;
        last = now;
        return chassis_def::kPeriodS;
    }
    const std::uint32_t delta = now - last;
    last = now;
    // 除以时钟频率（Hz）得到秒，不乘 1e-6（否则单位变成微秒）。
    const float dt = static_cast<float>(delta) / static_cast<float>(SystemCoreClock);
    if (dt <= 0.0f || dt > chassis_def::kMaxDtS)
        return chassis_def::kPeriodS;
    return dt;
}

// ---- 麦轮辅助 ---------------------------------------------------------------

using WheelSpeeds = std::array<float, 4>;
using Corner = algo::WheelIndex;

constexpr Corner kCornerOfWheel[4] = {
    algo::kFrontRight,
    algo::kFrontLeft,
    algo::kRearLeft,
    algo::kRearRight,
};

[[nodiscard]] inline float speedWithDeadband(float target)
{
    return (target > -chassis_def::kSpeedTargetDeadband &&
            target < chassis_def::kSpeedTargetDeadband)
               ? 0.0f
               : target;
}

inline algo::MecanumGeometry makeGeometry()
{
    algo::MecanumGeometry geom{};
    geom.wheel_radius_m   = chassis_def::kWheelRadiusM;
    geom.half_wheelbase_m = chassis_def::kHalfWheelbaseM;
    geom.half_track_m     = chassis_def::kHalfTrackM;
    geom.max_wheel_rad_s  = chassis_def::kMaxWheelRadS;
    for (unsigned esc = 0; esc < 4; ++esc)
        geom.wheel_sign[kCornerOfWheel[esc]] = chassis_def::kWheelDirection[esc];
    return geom;
}

inline WheelSpeeds cornerToWheel(const std::array<float, algo::kWheelCount>& corner)
{
    WheelSpeeds out{};
    for (unsigned esc = 0; esc < 4; ++esc)
        out[esc] = corner[kCornerOfWheel[esc]];
    return out;
}

// ---- 故障类型 ---------------------------------------------------------------

enum FaultBit : std::uint8_t
{
    kFaultWheelLost  = 1U << 0,
    kFaultMotorError = 1U << 1,
    kFaultOverTemp   = 1U << 2,
    kFaultBusOff     = 1U << 3,
    kFaultRemoteLost = 1U << 4,
};

struct FaultMonitor
{
    std::uint8_t  flags        = 0;
    std::uint8_t  wheels       = 0;
    bool          active       = false;
    std::uint32_t healthy_since = 0;
    std::uint32_t healthy_ms   = 0;
    std::uint32_t last_alarm_ms = 0;
    bool          led_on       = false;
    std::uint32_t last_led_ms  = 0;
};

struct AlarmPattern
{
    std::uint16_t tone;
    std::uint16_t times;
    std::uint16_t duration;
};

struct MelodyNote
{
    std::uint8_t  tone;
    std::uint16_t duration;
    std::uint16_t gap;
};

constexpr MelodyNote kTwinkle[] = {
    {1,170,40},{1,170,40},{5,170,40},{5,170,40},{6,170,40},
    {6,170,40},{5,340,90},{4,170,40},{4,170,40},{3,170,40},
    {3,170,40},{2,170,40},{2,170,40},{1,380,0},
};
constexpr std::size_t kTwinkleCount = sizeof(kTwinkle) / sizeof(kTwinkle[0]);

// ---- 故障辅助函数 -----------------------------------------------------------

inline AlarmPattern alarmFor(const std::uint8_t flags, const std::uint8_t wheel_mask)
{
    if (flags & kFaultWheelLost)
    {
        std::uint16_t beeps = 1;
        for (unsigned i = 0; i < 4; ++i)
            if (wheel_mask & (1u << i))
            {
                beeps = static_cast<std::uint16_t>(i + 1);
                break;
            }
        return {3, beeps, 130};
    }
    if (flags & kFaultBusOff)     return {5, 5, 80};
    if (flags & kFaultMotorError) return {6, 3, 120};
    if (flags & kFaultOverTemp)   return {7, 1, 400};
    return {4, 2, 150};
}

inline void logFaultEdge(const char* tag, const FaultMonitor& monitor,
                          motor::DjiM3508Motor (&wheels)[4])
{
    char detail[96];
    detail[0] = '\0';
    std::size_t used = 0;
    for (unsigned i = 0; i < 4; ++i)
    {
        if ((monitor.wheels & (1U << i)) == 0)
            continue;
        const auto err = wheels[i].extendedFeedback().error;
        const int written = std::snprintf(
            detail + used, sizeof(detail) - used,
            " ESC%u(err=%u,temp=%uC,online=%d)",
            i + 1, static_cast<unsigned>(err),
            static_cast<unsigned>(wheels[i].extendedFeedback().temperature_c),
            wheels[i].isOnline(chassis_def::kOfflineTimeoutMs) ? 1 : 0);
        if (written <= 0) break;
        used += static_cast<std::size_t>(written);
        if (used >= sizeof(detail)) break;
    }
    log_wrn("[chassis] %s flags=0x%02X%s", tag,
            static_cast<unsigned>(monitor.flags), detail);
}
