// Shell 任务主循环 + 命令表。
// 底盘命令见 cmds_chassis.cpp，系统/硬件命令见 cmds_system.cpp。
// 机械臂组新增命令请创建 cmds_arm.hpp/cpp 并在 CMD_TABLE 末尾追加条目。

#include "shell_task.hpp"
#include "cmds_chassis.hpp"
#include "cmds_system.hpp"

#include "cmsis_os2.h"
#include "logging.h"
#include "usart.h"
#include <windshell.hpp>

namespace
{
    void hw_uart_print(const std::string_view str)
    {
        log_raw(str.data(), static_cast<int>(str.size()));
    }

    // ---- 命令表（按功能分组） -----------------------------------------------
    // 底盘命令
    using namespace shell_chassis;
    using namespace shell_system;

    constexpr windshell::Command CMD_TABLE[] = {
        // 系统 / 硬件
        windshell::make_command<cmd_sys_info>   ("info",         "info"),
        windshell::make_command<cmd_imu>         ("imu",          "imu"),
        windshell::make_command<cmd_imu_cal>     ("imu_cal",      "imu_cal  (re-zero gyro bias, must be still)"),
        windshell::make_command<cmd_vofa>        ("vofa",         "vofa on|power|off (23ch, shared UART)"),
        windshell::make_command<cmd_referee>     ("referee",      "referee  (PM02 User port status)"),
        windshell::make_command<cmd_ui>          ("ui",           "ui on|off|test  (custom UI dashboard)"),
        windshell::make_command<cmd_ui_stat>     ("ui_stat",      "ui_stat  (UI USART1 TX diagnosis)"),
        windshell::make_command<cmd_can_diag>    ("can_diag",     "can_diag"),
        windshell::make_command<cmd_can_rate>    ("can_rate",     "can_rate  (reset counters, measure 1 s)"),
        windshell::make_command<cmd_power_status>("power_status", "power_status"),
        windshell::make_command<cmd_send_buzzer> ("buzzer",       "buzzer <tone> <times> <duration_ms>"),
        windshell::make_command<cmd_flash_test>  ("flash_test",   "flash_test (erases sector 0x007FE000)"),
        windshell::make_command<cmd_kv_set>      ("kv_set",       "kv_set <key> <value>"),
        windshell::make_command<cmd_kv_get>      ("kv_get",       "kv_get <key>"),
        windshell::make_command<cmd_kv_del>      ("kv_del",       "kv_del <key>"),
        // LED
        windshell::make_command<cmd_led>         ("led",          "led <r 0-255> <g> <b>"),
        windshell::make_command<cmd_led_auto>    ("led_auto",     "led_auto"),
        windshell::make_command<cmd_led_rgb>     ("led_rgb",      "led_rgb <r 0-255> <g> <b>"),
        windshell::make_command<cmd_led_on>      ("led_on",       "led_on"),
        windshell::make_command<cmd_led_off>     ("led_off",      "led_off"),
        // 遥控
        windshell::make_command<cmd_rc>          ("rc",           "rc  (show VT03/VT13 remote link state)"),
        // 底盘状态 / 诊断
        windshell::make_command<cmd_chassis>     ("chassis",      "chassis"),
        windshell::make_command<cmd_selftest>    ("selftest",     "selftest"),
        // 电机基准测试
        windshell::make_command<cmd_motor>       ("motor",        "motor <esc 1-4> <milliamps>"),
        windshell::make_command<cmd_motor_vel>   ("motor_vel",    "motor_vel <esc 1-4> <millirad/s>"),
        windshell::make_command<cmd_bmotor>      ("bmotor",       "bmotor <esc 1-4> <milliamps> (reverse)"),
        windshell::make_command<cmd_bmotor_vel>  ("bmotor_vel",   "bmotor_vel <esc 1-4> <millirad/s> (reverse)"),
        windshell::make_command<cmd_motor_stop>  ("motor_stop",   "motor_stop"),
        windshell::make_command<cmd_drive>       ("drive",        "drive <vx_mm_s> <vy_mm_s> <wz_mrad_s>"),
        // 安全
        windshell::make_command<cmd_stop>        ("stop",         "stop (emergency stop)"),
        windshell::make_command<cmd_estop>        ("estop",        "estop"),
        windshell::make_command<cmd_resume>       ("resume",       "resume"),
        windshell::make_command<cmd_bench>        ("bench",        "bench on|off (bypass remote for bench commands)"),
        windshell::make_command<cmd_pwr_outer>    ("outer",        "outer on|off (SC5 slow PI trim)"),
        windshell::make_command<cmd_pwr_outer_gain>("outer_gain",  "outer_gain <kp> <ki>"),
        windshell::make_command<cmd_pwr_outer_stat>("outer_stat",  "outer_stat (SC5 outer loop diagnosis)"),
        windshell::make_command<cmd_cap_ref>      ("cap_ref",      "cap_ref on|off (SC6 referee limit sync)"),
        windshell::make_command<cmd_cap_ref_stat> ("cap_ref_stat", "cap_ref_stat (referee limit sync status)"),
        windshell::make_command<cmd_ref_sim>      ("ref_sim",      "ref_sim <0..255> (simulate referee limit, 0=off)"),
        // PID / 限幅
        windshell::make_command<cmd_pid>          ("pid",          "pid <esc 0-4> <kp> <ki> <kd>"),
        windshell::make_command<cmd_speed_pid>    ("speed_pid",    "speed_pid <esc 0-4> <kp> <ki> <kd>"),
        windshell::make_command<cmd_current_pid>  ("current_pid",  "current_pid <esc 0-4> <kp> <ki> <kd>"),
        windshell::make_command<cmd_cascade>      ("cascade",      "cascade speed current|speed speed"),
        windshell::make_command<cmd_speed_limits> ("speed_limits", "speed_limits <esc 0-4> <integral> <max_a>"),
        // 航向补偿
        windshell::make_command<cmd_yaw>          ("yaw",          "yaw  (show heading compensation state)"),
        windshell::make_command<cmd_yaw_switch>   ("yaw_switch",   "yaw on|off"),
        windshell::make_command<cmd_yaw_pid>      ("yaw_pid",      "yaw_pid <kp> <kd>"),
        windshell::make_command<cmd_yaw_limit>    ("yaw_limit",    "yaw_limit <max_rad_s> <deadband_rad_s>"),
        // 特殊动作
        windshell::make_command<cmd_onwall>       ("onwall",       "onwall [deg] [time_s]"),
        windshell::make_command<cmd_wheelhold>    ("wheelhold",    "wheelhold on|off"),
        windshell::make_command<cmd_poshold>      ("poshold",      "poshold on|off  (hold position when sticks centred)"),
        windshell::make_command<cmd_yaw_follow>   ("yaw_follow",   "yaw_follow on|off  (heading hold follows the S switch)"),
        // 小陀螺波形
        windshell::make_command<cmd_spin>         ("spin",         "spin  (show spin waveform state)"),
        windshell::make_command<cmd_spin_wave>    ("spin_wave",    "spin_wave const|sine|bias|fusion"),
        windshell::make_command<cmd_spin_rate>    ("spin_rate",    "spin_rate <rad_per_s>"),
        windshell::make_command<cmd_spin_fusion>  ("spin_fusion",  "spin_fusion <amp_rad_s> <time_scale>"),
        windshell::make_command<cmd_spin_sine>    ("spin_sine",    "spin_sine <amp_rad_s> <freq_hz>"),
        // 超电（FDCAN2）
        windshell::make_command<cmd_cap>              ("cap",          "cap  (supercap status)"),
        windshell::make_command<cmd_cap_set>          ("cap_set",      "cap_set <en 0|1> <limit_w>  (DATA[2] = referee limit)"),
        windshell::make_command<cmd_cap_power>        ("cap_power",    "cap_power <watts>  (MANUAL P_target, NOT DATA[2])"),
        windshell::make_command<cmd_cap_auto>         ("cap_auto",     "cap_auto on|off  (P_target = DATA[2] + boost)"),
        windshell::make_command<cmd_cap_gear>         ("cap_gear",     "cap_gear on|off  (boost gear, also pause btn)"),
        windshell::make_command<cmd_cap_boost>        ("cap_boost",    "cap_boost <watts>  (boost amount, default 30)"),
        windshell::make_command<cmd_cap_power_status> ("cap_pwr_stat", "cap_pwr_stat  (last power limiter cycle snapshot)"),
        windshell::make_command<cmd_cap_diag>       ("cap_diag",     "cap_diag  (supercap + safety layer, read-only)"),
        windshell::make_command<cmd_cap_alarm>        ("cap_alarm",    "cap_alarm on|off  (beep every 2 s while offline)"),
        windshell::make_command<cmd_buzzer>       ("sound",        "sound on|off  (mute all automatic alarms)"),
        windshell::make_command<cmd_buzz>         ("buzz",         "buzz  (buzzer queue and last alarm source)"),
        windshell::make_command<cmd_island>       ("island",       "island  (show island motor status)"),
        // ---- 机械臂组在此行下方追加 cmd 条目 ----
    };

    alignas(32) windshell::DmaRingBuffer<256> g_rb __attribute__((section(".RAM_D2")));
    windshell::Shell shell(CMD_TABLE, hw_uart_print);

    struct InputBatch
    {
        char   data[g_rb.size()];
        size_t size;

        void feed(std::string_view span)
        {
            size += span.copy(data + size, span.size());
        }
    };
} // anonymous namespace

extern "C" void StartShellTask(void*)
{
    g_rb.reset();
    if (HAL_UART_Receive_DMA(&huart10, g_rb.data(), g_rb.size()) != HAL_OK)
    {
        log_err("WindShell: UART10 RX DMA init failed");
        osThreadExit();
    }

    static InputBatch batch;
    shell.show_prompt();
    for (;;)
    {
        const auto ndtr = __HAL_DMA_GET_COUNTER(huart10.hdmarx);
        batch.size = 0;
        const auto result = g_rb.sync_and_feed(batch, ndtr);
        if (result.status == windshell::DmaSyncStatus::invalid_ndtr)
        {
            log_err("WindShell: invalid UART10 RX DMA count");
            osThreadExit();
        }
        shell.feed(std::string_view(batch.data, result.bytes_fed));
        log_service();
        osDelay(1);
    }
}
