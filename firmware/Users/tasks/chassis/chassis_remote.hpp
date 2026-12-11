#pragma once
// 底盘遥控 / 键鼠输入处理、位置保持、单轮角度保持、登墙翻转。
// 从 chassis_task.cpp 拆出，所有状态封装在 chassis_remote::State 中。

#include "chassis_helpers.hpp"
#include "MecanumSolver.hpp"
#include "YawCompensator.hpp"
#include "dji_m3508.hpp"
#include "state.hpp"
#include <array>
#include <cstdint>
#include <cstddef>

namespace chassis_remote {

/// 跨循环持久状态（在 StartChassisTask 里声明为 static）
struct State
{
    // 子模式 + 拨轮分区
    int sub_mode  = 0;
    int dial_zone = 1;
    // 键鼠
    int           kb_gear          = 0;
    bool          kb_prev_shift    = false;
    bool          kb_prev_ctrl     = false;
    std::uint32_t kb_brake_until   = 0;
    // 按键上升沿
    bool prev_trigger = false;
    bool prev_rbtn    = false;
    bool prev_lbtn    = false;
    // 单轮角度保持
    bool  wheel_hold_init      = false;
    float wheel_hold_angle[4]  = {};
    // 位置保持 + 里程计
    bool  pos_hold_active = false;
    // 回位动作是否正在进行（带回差：超过 engage 开始，回到 stop 以内停止）
    bool  pos_hold_correcting = false;
    // 松手后开始计时的时刻（0 = 不在计时）。停稳 kPosHoldSettleMs 之后才锁参考点。
    std::uint32_t pos_hold_arm_ms = 0;
    float pos_hold_x      = 0.0f;
    float pos_hold_y      = 0.0f;
    float odo_x           = 0.0f;
    float odo_y           = 0.0f;
    // 非S档锁底盘日志节流
    bool safe_logged = false;
    // 遥控断线音效 / 灯效
    bool          remote_was_online    = false;
    std::uint32_t remote_lost_led_until = 0;
    std::size_t   melody_index         = 0;
    std::uint32_t melody_next_ms       = 0;
        // 断线防抖：换档瞬间可能丢几帧，必须持续离线才告警
        std::uint32_t offline_since_ms     = 0;
        bool          loss_announced       = false;
    // 航向补偿调试量（供 ChassisCommandState 读取）
    float yaw_target_dbg  = 0.0f;
    float yaw_current_dbg = 0.0f;
    float yaw_error_dbg   = 0.0f;
    float yaw_comp_dbg    = 0.0f;
    bool  yaw_holding_dbg = false;
};

/// 执行一次遥控 / 键鼠输入处理。
///
/// 返回 true  → 本帧已完成 state::write(snapshot) + flushBus()，
///              调用方只需 frame_sync(); continue;
/// 返回 false → 未处理完，调用方继续执行电机控制循环。
///              wheel_targets / drive_all 仅在返回 false 时有意义。
bool step(State& s,
          motor::DjiM3508Motor (&wheels)[4],
          algo::MecanumSolver& solver,
          algo::YawCompensator& yaw_comp,
          bool           yaw_enabled,
          algo::YawGains& yaw_gains,
          ChassisState&  snapshot,
          float          dt_s,
          std::uint32_t  now_ms,
          WheelSpeeds&   wheel_targets,
          bool&          drive_all);

/// 小陀螺本周期实际下发的自转角速度（rad/s）与轮速预算算出的上限（rad/s）。
/// 仅供 chassis 命令做验收显示，不参与控制。
[[nodiscard]] float spinOmegaDebug();
[[nodiscard]] float spinCapDebug();

} // namespace chassis_remote
