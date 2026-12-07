#pragma once

#include "fdcan.h"
#include "stm32h7xx_hal.h"

#include <cstdint>

// 登岛机构（前部履带 + 后部腿关节）。
// 参数集中在 island_motor_def.hpp，硬件定型后改那一个文件即可。
namespace island
{
    /// 四个机构在 0x200 帧内的槽位顺序（与底盘编号规则一致）。
    enum class Index : std::uint8_t
    {
        rightTrack = 0, // 右前 ESC1 履带
        leftTrack = 1,  // 左前 ESC2 履带
        leftLeg = 2,    // 左后 ESC3 腿关节
        rightLeg = 3,   // 右后 ESC4 腿关节
    };

    /// 初始化总线并注册 4 个电机。返回 false 表示总线初始化失败。
    bool init();

    /// 1 kHz 调用：采样 → 控制 → 每周期只发一次 0x200 组帧。
    void poll(float dt_s);

    // ---- 履带（速度控制）----
    void setTrackSpeed(Index which, float rad_s);
    void stopTracks();
    [[nodiscard]] float trackSpeed(Index which);

    // ---- 腿关节（位置控制）----
    void setLegTarget(Index which, float rad);
    void extendLegs();
    void retractLegs();
    void stopLegs();
    [[nodiscard]] float legTarget(Index which);
    [[nodiscard]] float legPosition(Index which);

    // ---- 整体 ----
    void stopAll();

    /// 登岛机构是否正在动作（履带在转 或 腿关节未到位）。
    /// 用于和底盘小陀螺模式互锁。
    [[nodiscard]] bool active();

    /// 四个电机的在线掩码（bit0..3 对应 Index 0..3）。
    [[nodiscard]] std::uint8_t onlineMask();

    /// 打印一行状态（供 shell 的 island 命令）。
    void printStatus();
}
