#pragma once

#include <cstdint>

// 裁判系统接收（PM02 的 User 口 → USART1，115200 8N1）
//
// 链路：服务器 ↔ 主控模块(MC02) ↔ 电源管理模块(PM02) ↔ User 3-pin ↔ USART1
// 帧格式：0xA5 + len + seq + CRC8 + cmd_id + data + CRC16（RPL 库解析）
//
// 本模块只负责"收 + 解析 + 发布状态"，不参与功率决策；
// 功率策略由 chassis_task / supercap 读取 RefereeState 后自行决定。
namespace referee
{
    /// 启动 USART1 的 DMA 空闲接收。可在任务上下文调用一次。
    bool init();

    /// 周期性调用（建议 200~500 Hz）：把收到的字节喂给解析器并发布 RefereeState。
    void poll();

    /// 中断上下文：DMA 空闲事件里由 HAL 回调转发过来（size = 本次收到的字节数）。
    void onBurst(std::uint16_t size);
}
