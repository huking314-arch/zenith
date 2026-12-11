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
// 松手位置保持开关（默认开）：poshold on|off
void cmd_poshold(std::string_view arg);
// 航向补偿是否跟随档位（默认开）：yaw_follow on|off
void cmd_yaw_follow(std::string_view arg);
// 小陀螺：spin 显示 / spin_wave const|sine|bias / spin_rate <rad_s> / spin_sine <amp> <freq_hz>
void cmd_spin();
void cmd_spin_wave(std::string_view arg);
void cmd_spin_rate(float rad_s);
void cmd_spin_sine(float amp, float freq);

} // namespace shell_chassis
