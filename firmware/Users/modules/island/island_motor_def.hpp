#pragma once

#include "fdcan.h"
#include "stm32h7xx_hal.h"

#include <cstdint>

// ============================================================================
// 登岛模块电机定义与参数
//
// 本文件集中存放**尚未确定**的硬件与控制参数。所有带 [TODO] 的项等硬件定型后
// 直接改这里即可，不需要动 island 模块或 chassis_task 的代码。
//
// 设计约定（已确定）：
//   - 总线：FDCAN3（PD12 / PD13），1 Mbps Classic
//   - ID 规则：沿用底盘，右前=1、左前=2、左后=3、右后=4
//   - 组帧：与底盘同构，每周期只发 1 帧 0x200，承载 4 个电机电流
//   - 履带在**前部**（左前、右前），腿关节在**后部**（左后、右后）
//   - 控制：履带走速度环，腿关节走位置环（转速环串位置环）
//   - 登岛机构动作期间**禁止进入小陀螺（SPIN）模式**
// ============================================================================
namespace island_def
{
    // ---------------------------------------------------------------- 总线
    /// 登岛电机所在总线。固定为 FDCAN3。
    constexpr FDCAN_HandleTypeDef* kCanBus = &hfdcan3;

    // ---------------------------------------------------------------- ESC ID
    // 沿用底盘编号，方便记忆；顺序即 0x200 帧内的槽位顺序。
    constexpr std::uint8_t kEscIdRightTrack = 1; // 右前：履带
    constexpr std::uint8_t kEscIdLeftTrack = 2;  // 左前：履带
    constexpr std::uint8_t kEscIdLeftLeg = 3;    // 左后：腿关节
    constexpr std::uint8_t kEscIdRightLeg = 4;   // 右后：腿关节

    // ---------------------------------------------------------- [TODO] 电机型号
    // 待确定：履带与腿关节分别用哪种电机。
    //   1) 大疆 M3508 + C620（CAN 电流控制，标准帧 0x200）
    //   2) 达妙 DM4310（DM 私有协议，扩展/特定 ID）
    //   3) 其他
    // 目前按 M3508 + C620 实现，若改型需要替换驱动类。
    constexpr bool kMotorsAreC620 = true; // [TODO] 确认后改

    /// 是否有编码器反馈。[TODO] 若履带无反馈，只能开环电流控制。
    constexpr bool kTrackHasEncoder = true; // [TODO] 确认后改

    // ------------------------------------------------- [TODO] 腿关节角度范围
    // 待确定：靠机械结构标定。单位 rad（输出轴，减速比已折算）。
    // 这两个值是位置环的目标角度，必须与实际机械限位一致。
    constexpr float kLegRetractedRad = 0.0f; // [TODO] 收起位置
    constexpr float kLegExtendedRad = 1.6f;  // [TODO] 放下位置

    /// 软限位：[retracted, extended] 之外不允许下发目标，防止顶死结构。
    constexpr bool kLegSoftLimitEnable = true;

    // -------------------------------------------------------- 速度与限幅
    /// 履带最大线速度（输出轴 rad/s）。[TODO] 按履带轮径和结构定。
    constexpr float kTrackMaxRadS = 20.0f;

    /// 腿关节最大回位速度（输出轴 rad/s）。
    constexpr float kLegMaxRadS = 6.0f;

    /// 速度环目标死区：低于此值直接当 0，防止小目标堵转发热。
    /// 与底盘的 kSpeedTargetDeadband 同一原因（M3508 起转门槛 0.6~0.8 rad/s）。
    constexpr float kSpeedTargetDeadband = 0.10f;

    // -------------------------------------------------------- 位置环参数
    /// 位置环比例增益（1/s）。
    constexpr float kLegPosKp = 20.0f;

    /// 到位判定死区（rad）。0.02 rad ≈ 1.1°。
    constexpr float kLegPosDeadbandRad = 0.02f;

    /// 最小爬行速度（rad/s）。必须高于起转门槛，否则低速会卡住不回位。
    constexpr float kLegCreepRadS = 1.2f;

    /// 位置环超时（ms）。超时未到位则放弃并卸力，防止堵转顶死。
    constexpr std::uint32_t kLegPosTimeoutMs = 3000;

    // -------------------------------------------------------- 保护阈值
    /// 掉线判定超时（ms），与底盘 C6 保持一致。
    constexpr std::uint32_t kOfflineTimeoutMs = 150;

    /// 过温阈值（°C）。
    constexpr float kMaxTemperatureC = 70.0f;

    /// 恢复防抖（ms）：连续稳定在线这么久才退出故障态。
    constexpr std::uint32_t kRecoverStableMs = 400;

    // -------------------------------------------------------- 互锁
    /// 登岛机构动作期间禁止进入小陀螺模式（四轮+登岛同时耗电，易饱和/欠压）。
    constexpr bool kBlockSpinWhileIslandActive = true;

    /// 判定"登岛机构正在动作"的履带速度阈值（rad/s）。
    constexpr float kIslandActiveTrackRadS = 0.5f;

    /// 判定"腿关节正在动作"的角度误差阈值（rad）。
    constexpr float kIslandActiveLegErrRad = 0.05f;
}
