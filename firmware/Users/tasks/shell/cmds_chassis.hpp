#pragma once
// 底盘专属 Shell 命令（电机/PID/驾驶/航向/自检等）。
// 由 cmds_chassis.cpp 实现，shell_task.cpp 组表引用。
// 机械臂组请另建 cmds_arm.hpp/cpp，不要往这里加。

#include <cstdint>
#include <string_view>

namespace shell_chassis
{

void cmd_chassis();
void cmd_motor(int esc, int milliamps);
void cmd_motor_vel(int esc, int millirad);
void cmd_bmotor(int esc, int milliamps);
void cmd_bmotor_vel(int esc, int millirad);
void cmd_motor_stop();
void cmd_stop();
void cmd_estop();
void cmd_resume();
// 台架模式：bench on|off（遥控在线时也让 motor 命令生效）
void cmd_bench(std::string_view mode);
// SC5 慢速外环：outer on|off / outer_gain <kp> <ki> / outer_stat
void cmd_pwr_outer(std::string_view mode);
void cmd_pwr_outer_gain(float kp, float ki);
void cmd_pwr_outer_stat();
// SC6 裁判功率上限同步：cap_ref on|off / cap_ref_stat
void cmd_cap_ref(std::string_view mode);
void cmd_cap_ref_stat();
// SC6 压测 (e)：模拟裁判上限跳变 ref_sim <W>（0 = 关闭）
void cmd_ref_sim(int watts);
void cmd_speed_limits(int esc, float integral_limit, float max_output);
void cmd_pid(int esc, float kp, float ki, float kd);
void cmd_speed_pid(int esc, float kp, float ki, float kd);
void cmd_current_pid(int esc, float kp, float ki, float kd);
void cmd_cascade(std::string_view outer, std::string_view inner);
void cmd_drive(int vx_mm, int vy_mm, int wz_mrad);
void cmd_selftest();
void cmd_yaw();
void cmd_yaw_switch(std::string_view arg);
void cmd_yaw_pid(float kp, float kd);
void cmd_yaw_limit(float max_comp, float deadband);
void cmd_onwall(float deg, float time_s);
void cmd_wheelhold(std::string_view arg);
// 位置保持（默认开）：poshold on|off
void cmd_poshold(std::string_view arg);
// 航向补偿是否跟随档位（默认开）：yaw_follow on|off
void cmd_yaw_follow(std::string_view arg);
// 小陀螺：spin 显示 / spin_wave const|sine|bias|fusion / spin_rate <rad_s> / spin_sine <amp> <freq_hz>
void cmd_spin();
void cmd_spin_wave(std::string_view arg);
void cmd_spin_rate(float rad_s);
void cmd_spin_fusion(float amp, float scale);
void cmd_spin_sine(float amp, float freq);
// 超电（SC2）：cap 显示状态 / cap_set <en 0|1> <limit_w> 手动覆写
void cmd_cap();
void cmd_cap_set(int en, int limit_w);
// SC4：设置功率限制器目标（P_target，W，会自动切到手动模式）：cap_power <watts>
// 注意：这个值改的是 MCU 侧功率限制器的目标，不是 DATA[2] 裁判功率上限。
void cmd_cap_power(float watts);
// SC4 自动模式（默认开）：P_target = DATA[2] + 加速量。cap_auto on|off
void cmd_cap_auto(std::string_view arg);
// SC4 加速档开关（也可按遥控暂停键）：cap_gear on|off
void cmd_cap_gear(std::string_view arg);
// SC4 加速量（W，默认 30）：cap_boost <watts>
void cmd_cap_boost(float watts);
// SC4：显示上一周期功率限制器观测量
void cmd_cap_power_status();
// SC6 压测排障：一行打印超电状态 + 安全层输入（只读）
void cmd_cap_diag();
// 超电失联蜂鸣报警开关（默认开）：cap_alarm on|off
void cmd_cap_alarm(std::string_view arg);
// 报警声总开关（默认开）：buzzer on|off。只静音，不关闭保护动作。
void cmd_buzzer(std::string_view arg);
// 蜂鸣诊断：buzz（声音开关、队列积压、累计次数、最后来源）
void cmd_buzz();
// 登岛四轴在线、位置、速度、电流和温度
void cmd_island();

} // namespace shell_chassis
