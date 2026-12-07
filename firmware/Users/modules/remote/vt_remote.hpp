#pragma once

#include "stm32h7xx_hal.h"
#include <cstdint>
#include <span>

// VT03/VT13 图传链路接收 + RPL 解析。
// 协议：发送端 UART 口 921600 8N1，每 14 ms 输出 21 字节帧（A9 53 + 17 字节位压缩载荷 + CRC16）。
// 同一串口上还承载裁判系统风格的 0xA5 帧（0x0302 自定义控制器 / 0x0304 遥控数据）。
namespace remote
{
    struct Config
    {
        UART_HandleTypeDef* uart;
        uint32_t timeout_ms = 400;   ///< 超过这个时间没有合法帧就断控清零
        float stick_deadband = 0.03f;
    };

    /// 运行统计，供 shell 的 rc 命令查看。
    struct Stats
    {
        std::uint32_t bytes;        ///< 累计收到的字节数
        std::uint32_t total_frames; ///< RPL 解析成功的总帧数（CRC 全部通过）
        std::uint32_t vt03_frames;  ///< VT03 遥控帧（含重复帧）
        std::uint32_t dup_frames;   ///< 与上一帧载荷完全相同的帧数
        std::uint32_t cc_frames;    ///< 0x0302 自定义控制器帧（CRC 有效）
        std::uint32_t rc_frames;    ///< 0x0304 遥控数据帧（CRC 有效）
        std::uint32_t push_errors;  ///< 喂给 Parser 时被拒绝的批次数
        std::uint32_t last_rx_ms;   ///< 最近一帧 VT03 的时刻
        std::uint32_t age_ms;       ///< now - last_rx_ms
        bool online;                ///< VT03 链路在线
        bool cc_online;             ///< 自定义控制器在线
    };

    bool init(const Config& cfg);
    void poll();
    void feedBytes(std::span<const std::uint8_t> bytes);
    [[nodiscard]] float normalizeStick(uint16_t raw, float deadband = 0.03f);
    [[nodiscard]] Stats stats();
}
