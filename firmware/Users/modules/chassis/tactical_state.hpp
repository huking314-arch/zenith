#pragma once

#include <cstdint>

// SC6 战术状态机。
//
// 优先级（从高到低）：FaultSafe > CapOffline > RefereeOffline > LowEnergy >
//                     Climb > Boost > Normal
//
// 滞回（避免在阈值附近反复跳变）：
//   能量：进入 LowEnergy < 15%，退出 > 20%
//   缓冲能量：进入低压保护 < 30 J，退出 > 40 J
//   裁判离线：进入 > 1200 ms 无帧，退出立即（收到一帧即恢复）
namespace zenith::tactical
{
    enum class State : std::uint8_t
    {
        Normal = 0,
        Boost,
        Climb,
        LowEnergy,
        CapOffline,
        RefereeOffline,
        FaultSafe,
    };

    struct Input
    {
        bool         fault_safe;
        bool         cap_online;
        bool         cap_available;
        bool         referee_online;
        bool         boost_gear;      // 加速档拨杆
        bool         climb;           // 登岛请求
        std::uint8_t energy_pct;
        std::uint16_t buffer_energy_j;
        std::uint32_t referee_age_ms; // 距上一帧裁判数据的时间
    };

    constexpr std::uint8_t  kEnergyEnterPct   = 15;
    constexpr std::uint8_t  kEnergyExitPct    = 20;
    constexpr std::uint16_t kBufferEnterJ     = 30;
    constexpr std::uint16_t kBufferExitJ      = 40;
    constexpr std::uint32_t kRefereeOfflineMs = 1200;

    /// 每个控制周期调用一次。内部保存滞回状态，只在单一任务里调用。
    inline State evaluate(const Input& in)
    {
        struct Mem
        {
            bool low_energy{false};
            bool low_buffer{false};
        };
        static Mem mem{};

        // 能量滞回
        if (!mem.low_energy && in.energy_pct < kEnergyEnterPct)
            mem.low_energy = true;
        else if (mem.low_energy && in.energy_pct > kEnergyExitPct)
            mem.low_energy = false;

        // 缓冲能量滞回
        if (!mem.low_buffer && in.buffer_energy_j < kBufferEnterJ)
            mem.low_buffer = true;
        else if (mem.low_buffer && in.buffer_energy_j > kBufferExitJ)
            mem.low_buffer = false;

        if (in.fault_safe)
            return State::FaultSafe;
        if (!in.cap_online || !in.cap_available)
            return State::CapOffline;
        if (!in.referee_online || in.referee_age_ms > kRefereeOfflineMs)
            return State::RefereeOffline;
        if (mem.low_energy || mem.low_buffer)
            return State::LowEnergy;
        if (in.climb)
            return State::Climb;
        if (in.boost_gear)
            return State::Boost;
        return State::Normal;
    }

    inline const char* name(const State s)
    {
        switch (s)
        {
        case State::Normal:         return "NORMAL";
        case State::Boost:          return "BOOST";
        case State::Climb:          return "CLIMB";
        case State::LowEnergy:      return "LOW_ENERGY";
        case State::CapOffline:     return "CAP_OFFLINE";
        case State::RefereeOffline: return "REF_OFFLINE";
        case State::FaultSafe:      return "FAULT_SAFE";
        }
        return "?";
    }

    /// 该状态下是否允许借用超电功率（加速档）。
    inline bool boostAllowed(const State s)
    {
        return s == State::Normal || s == State::Boost || s == State::Climb;
    }

    /// 该状态下是否必须在遥控层拒绝切档（而不是只在安全层收敛 boost）。
    inline bool gearLocked(const State s)
    {
        return s == State::FaultSafe || s == State::CapOffline ||
               s == State::LowEnergy;
    }
} // namespace zenith::tactical
