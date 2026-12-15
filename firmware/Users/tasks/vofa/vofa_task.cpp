#include "vofa_task.hpp"
#include "logging.h"
#include "cmsis_os2.h"

#include "usart.h"
#include "state.hpp"

#include <atomic>
#include <cstring>

// JustFloat 协议：N 个 float 小端 + 帧尾 0x00 0x00 0x80 0x7F（+Inf）。
//
// 输出走 UART10（115200 8N1），也就是无线调试器透传出来的 COM21 ——
// 和 WindShell 是同一条物理链路，所以必须二选一（vofa on|off）。
// 96 B/帧 ÷ (115200/10) ≈ 8.3 ms。100 Hz 时占用约 83% 带宽，
// 仍低于 UART10 的有效吞吐，满足 SC5 的 100--200 Hz 最低采样要求。
//
// SC5 功率通道（23 ch），供功率模型参数拟合与外环观测：
//   ch0..3   cmd_raw[0..3]     进入限幅器的 C620 原始电流（模型输入 I）
//   ch4..7   rotor_rpm[0..3]   转子转速（模型输入 rpm）
//   ch8      P_pred_initial    限幅前四轮预测总功率（W）
//   ch9      P_pred_limited    限幅后预测总功率（W）
//   ch10     P_target          MCU 侧功率目标（W）
//   ch11     chassis_power     超电实测底盘功率（W）
//   ch12     motor_power       超电实测电机功率（W）
//   ch13     vbat              母线电压（V）
//   ch14     scale_factor      本周期缩放系数（1.0 = 未限幅）
//   ch15     was_limited       本周期是否限幅（0/1）
//   ch16     energy_pct        超电能量百分比（0~100）
//   ch17     p_ref_w           DATA[2] 裁判功率上限（W）
//   ch18     boost_eff_w       本周期生效的加速量（W）
//   ch19     t_ms              HAL_GetTick() 时间戳（ms，用于 CSV 时间对齐）
//   ch20     p_meas_lpf_w      LPF 滤波后的裁判实测底盘功率（W）
//   ch21     outer_correction_w 外环 PI 修正量（W，OFF 时=0）
//   ch22     p_eff_w           外环输出功率目标（W，OFF 时=P_target）
namespace
{
    constexpr size_t CHANNELS = 23;
    constexpr size_t TAIL_SIZE = 4;
    constexpr size_t FRAME_SIZE = CHANNELS * sizeof(float) + TAIL_SIZE;

    // JustFloat 帧尾：+Inf 的 IEEE754 表示。
    constexpr uint32_t FRAME_TAIL_WORD = 0x7F800000u;
    constexpr uint32_t kPeriodMs = 10;              // idle polling delay
    constexpr uint32_t kInterFrameDelayMs = 1;      // TX itself is about 8.3 ms at 115200 baud
    constexpr uint32_t kTxTimeoutMs = 12;

    // 底盘减速比 + 输出轴 rad/s -> 转子 rpm
    constexpr float kGearRatio = 3591.0f / 187.0f;
    constexpr float kRadPerSecToRpm = 9.549296585513721f;   // 60 / (2π)

    alignas(32) uint8_t g_frame[FRAME_SIZE] __attribute__((section(".RAM_D2")));

    std::atomic<int> g_mode{VOFA_MODE_OFF};

    // 任务内不能打日志（栈只有 2 KB，printf 可能溢出），用计数器暴露状态。
    std::atomic<uint32_t> g_ok{0};
    std::atomic<uint32_t> g_fail{0};
    std::atomic<uint8_t> g_last_rc{0xFF};

    void writeChannel(const size_t index, const float value)
    {
        std::memcpy(g_frame + index * sizeof(float), &value, sizeof(float));
    }

    void buildFrame()
    {
        const auto pl = state::get<PowerLimitState>();
        const auto cap = state::get<SuperCapState>();
        const auto ch = state::get<ChassisState>();

        for (size_t i = 0; i < 4; ++i)
        {
            writeChannel(i, pl.cmd_raw[i]);
            writeChannel(4 + i, ch.speed_rad_s[i] * kGearRatio * kRadPerSecToRpm);
        }
        writeChannel(8, pl.p_pred_initial_w);
        writeChannel(9, pl.p_pred_limited_w);
        writeChannel(10, pl.p_target_w);
        writeChannel(11, static_cast<float>(cap.chassis_power_w));
        writeChannel(12, static_cast<float>(cap.motor_power_w));
        writeChannel(13, cap.vbat_v);
        writeChannel(14, pl.scale_factor);
        writeChannel(15, pl.was_limited ? 1.0f : 0.0f);
        writeChannel(16, pl.energy_pct);
        writeChannel(17, pl.p_ref_w);
        writeChannel(18, pl.boost_eff_w);
        writeChannel(19, static_cast<float>(HAL_GetTick()));   // t_ms
        writeChannel(20, pl.p_meas_lpf_w);                     // LPF 实测功率
        writeChannel(21, pl.outer_correction_w);               // 外环修正量
        writeChannel(22, pl.p_eff_w);                          // 外环输出目标
    }
} // namespace

extern "C" void VofaSetMode(const int mode)
{
    if (mode == VOFA_MODE_ON) log_stream_mode(1);
    g_mode.store(mode == VOFA_MODE_ON ? VOFA_MODE_ON : VOFA_MODE_OFF);
    if (mode != VOFA_MODE_ON) log_stream_mode(0);
}

extern "C" int VofaGetMode()
{
    return g_mode.load(std::memory_order_relaxed);
}

extern "C" uint32_t VofaSentFrames()
{
    return g_ok.load(std::memory_order_relaxed);
}

extern "C" uint32_t VofaFailedFrames()
{
    return g_fail.load(std::memory_order_relaxed);
}

extern "C" uint32_t VofaLastResult()
{
    return g_last_rc.load(std::memory_order_relaxed);
}

extern "C" void StartVofaTask(void* argument)
{
    (void)argument;

    for (;;)
    {
        const int mode = g_mode.load(std::memory_order_relaxed);
        if (mode != VOFA_MODE_ON)
        {
            osDelay(kPeriodMs);
            continue;
        }

        // Let any text DMA already in flight complete before streaming.
        if (huart10.gState != HAL_UART_STATE_READY) { osDelay(1); continue; }
        buildFrame();
        if (!log_stream_acquire()) { osDelay(1); continue; }
        std::memcpy(g_frame + CHANNELS * sizeof(float), &FRAME_TAIL_WORD, TAIL_SIZE);
        const HAL_StatusTypeDef rc =
            HAL_UART_Transmit(&huart10, g_frame, FRAME_SIZE, kTxTimeoutMs);
        log_stream_release();
        if (rc == HAL_OK)
            g_ok.store(g_ok.load(std::memory_order_relaxed) + 1U, std::memory_order_relaxed);
        else
        {
            g_fail.store(g_fail.load(std::memory_order_relaxed) + 1U, std::memory_order_relaxed);
            g_last_rc.store(static_cast<uint8_t>(rc), std::memory_order_relaxed);
        }

        // Yield after the blocking transfer.
        osDelay(kInterFrameDelayMs);
    }
}
