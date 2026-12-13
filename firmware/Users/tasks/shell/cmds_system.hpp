#pragma once
// 系统 / 硬件 Shell 命令（系统信息、IMU、CAN 诊断、Flash、KV、蜂鸣器、LED、遥控状态）。
// 由 cmds_system.cpp 实现，shell_task.cpp 组表引用。

#include <cstdint>
#include <string_view>

namespace shell_system
{

void cmd_sys_info();
void cmd_imu();
// 手动重标定陀螺零偏（车必须静止），交给 ins 任务执行
void cmd_imu_cal();
// VOFA+ JustFloat 数据流（只有 SC5 功率 16 通道）：vofa on | off
void cmd_vofa(std::string_view mode);

// VOFA 数据流控制（weak 兜底在 tasks/stubs/stubs.cpp）。
// VOFA 与 Shell 共用 USB CDC，必须二选一。
extern "C" void VofaSetMode(int mode);
extern "C" int VofaGetMode();
// 任务内计数器（任务栈小、不能打日志，只能靠这些观测）
extern "C" uint32_t VofaSentFrames();
extern "C" uint32_t VofaFailedFrames();
extern "C" uint32_t VofaLastResult();
void cmd_can_diag();
// 清零 CAN 统计后等 1 s 打印，数值即帧率（一次读出全部验收项）
void cmd_can_rate();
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
