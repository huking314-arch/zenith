#pragma once

// SC5 慢速实测外环：用超电上报的底盘功率校正模型前馈。
//
// 结构：
//   500 Hz 前馈：ChassisPowerLimiter 用 I/rpm 模型算 P_pred，抗瞬态
//   慢速外环  ：本模块把超电 motor_power_w 与目标功率的慢漂移积分回来，抵消
//               电池掉压 / 电机温升 / 模型残差带来的稳态偏差
//
//   P_eff = P_target − trim，trim ∈ [0, +15 W]（单向）
//   实测偏高（err > 0）→ P_target 收紧；实测偏低不动作（轻载是正常的）。
//   注意 P_target 是功率上限而不是设定值，所以不允许"放宽"上限。
//
// 安全：
//   * 默认开启（可用 `outer off` 关闭），仍受 0..+15 W 单向钳位
//   * 实测功率长期不可信（超电关闭 / motor_power_w = 0）时自动退出并清零
//   * 积分在 FAULT_SAFE、超电离线、目标突变时清零
namespace power_outer
{
    /// 每 2~10 ms 调用一次。measured_w 用超电上报的 motor_power_w。
    void update(float measured_w, float target_w, bool measured_valid,
                bool fault_safe, float dt_s);

    /// 叠加到 P_target 上的修正量（W），已含钳位。
    [[nodiscard]] float trimW();

    /// 校正后的有效目标（未做下限钳位，调用方负责）。
    [[nodiscard]] float applyW(float target_w);

    void setEnabled(bool on);
    [[nodiscard]] bool enabled();
    void setGains(float kp, float ki);
    [[nodiscard]] float kp();
    [[nodiscard]] float ki();

    /// 诊断量
    struct Diag
    {
        float trim_w;
        float error_w;
        float filtered_w;
        bool  valid;
    };
    [[nodiscard]] Diag diag();
} // namespace power_outer
