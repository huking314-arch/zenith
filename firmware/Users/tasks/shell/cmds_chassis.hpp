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

} // namespace shell_chassis
