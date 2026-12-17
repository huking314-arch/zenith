#pragma once

#include "fdcan.h"
#include "supercap_safety.hpp"

#include <cstdint>

// 群星战队 超级电容模组 Plus（FDCAN2，1 Mbps Classic）。
//   控制帧 0x001：DATA[0] 使能，DATA[2] 底盘功率上限，DLC 8，其余填 0
//   反馈帧 0x100：DATA[3] 电机功率（发送时右移 1 位，读时 <<1 还原 0..500 W）
//                 DATA[4] 母线电压（发送时 ×10，读时 /10 还原）
//
// 注意：DATA[2] 必须**恒为裁判系统底盘功率上限**（常量），
namespace supercap
{
    /// 注册 0x100 回调。必须在 motor::MotorBase::initBus(&hfdcan2) 之前调用，
    /// 否则硬件滤波器里没有 0x100，帧会被静默丢弃。
    bool init();

    /// 500 Hz 主循环调用：内部 5 分频 = 100 Hz 发送 0x001，并刷新 SuperCapState。
    /// 手册要求发送频率 > 10 Hz（离线后还要"1 秒内收到 10 次"才恢复），所以固定 100 Hz。
    void poll(std::uint32_t now_ms);

    /// 是否在线（内部统一用 HAL_GetTick，与 ISR 里的时间戳同一时钟域）。
    [[nodiscard]] bool isOnline(std::uint32_t timeout_ms = 200);

    /// 上电以来是否收到过至少一帧 0x100。没接超电时为 false，此时不报警。
    [[nodiscard]] bool everSeen();

    // 下发指令（shell 的 cap_set 与后续的功率限制器都走这里）
    void setCommand(bool enable, std::uint8_t power_limit_w);
    void setEnable(bool enable);
    void setPowerLimit(std::uint8_t power_limit_w);
    [[nodiscard]] bool enabled();
    [[nodiscard]] std::uint8_t powerLimit();

    /// 失联蜂鸣报警开关（默认开）。台架不接超电时可关掉。
    void setAlarm(bool on);
    [[nodiscard]] bool alarmEnabled();

    // ---- SC4：功率限制器目标（P_target）-------------------------------------
    // P_target 是 MCU 侧功率限制器的输入，随档位/缓冲能量动态变化。
    // DATA[2]（setPowerLimit）是恒定的裁判功率上限，两者是不同的量，
    // 切勿把 P_target 写进 DATA[2]。
    //
    // 两种模式：
    //   手动（auto=off）：P_target 就是 setPTarget() 设的值（台架调试用）。
    //   自动（auto=on，默认）：P_target = DATA[2] + 有效加速量，其中有效加速量
    //     由档位（boost 开关）和超电能量共同决定，见 effectivePTarget()。
    void setPTarget(float p_target_w);
    [[nodiscard]] float pTarget();

    // 自动模式开关（默认开）。shell: cap_auto on|off
    void setAuto(bool on);
    [[nodiscard]] bool autoEnabled();

    // 加速档：boost 开关 + 加速量（默认 30 W）。shell: cap_gear / cap_boost
    void setBoostEnabled(bool on);
    [[nodiscard]] bool boostEnabled();
    void setBoostW(float watts);
    [[nodiscard]] float boostW();

    // SC8 档位预设（常规档 / 加速档），由 cap_gear 与暂停键统一切换：
    //   常规档 fast=false：自动 DATA[2] + 50 W → P_target 100 W，功率闭环 ON，超电使能 ON
    //   加速档 fast=true ：手动 P_target 300 W（有效约 196 W），开环，超电使能 ON
    // 上电默认常规档。
    void applyGearPreset(bool fast);
    [[nodiscard]] bool fastGear();

    /// 本周期实际生效的加速量（已按能量门限折算，可能为 0）。
    [[nodiscard]] float effectiveBoostW();
    [[nodiscard]] safety::Decision powerDecision();

    /// 本周期真正给功率限制器用的目标值。
    /// 自动模式：DATA[2] + effectiveBoostW()；手动模式：pTarget()。
    [[nodiscard]] float effectivePTarget();

    void setRefereeLimit(float watts);
    void setRefereeOnline(bool online);
    void setBufferEnergy(float joules, bool valid);
}
