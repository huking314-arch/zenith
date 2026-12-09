#pragma once
// 系统 / 硬件 Shell 命令（系统信息、IMU、CAN 诊断、Flash、KV、蜂鸣器、LED、遥控状态）。
// 由 cmds_system.cpp 实现，shell_task.cpp 组表引用。

#include <string_view>

namespace shell_system
{

void cmd_sys_info();
void cmd_imu();
void cmd_can_diag();
void cmd_power_status();
void cmd_send_buzzer(int tone, int times, int duration);
void cmd_flash_test();
void cmd_kv_set(std::string_view key, std::string_view value);
void cmd_kv_get(std::string_view key);
void cmd_kv_del(std::string_view key);
void cmd_led(int r, int g, int b);
void cmd_led_rgb(int r, int g, int b);
void cmd_led_on();
void cmd_led_off();
void cmd_led_auto();
void cmd_rc();

} // namespace shell_system
