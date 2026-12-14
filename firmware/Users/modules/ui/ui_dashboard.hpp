#pragma once

#include <cstdint>

// 自定义 UI 仪表盘（SC6）
//
// 设计约束（firmware/docs/SC6_裁判系统自定义UI设计.md）：
//   - UI 只显示状态，不参与功率控制
//   - 不在 500 Hz 底盘环里阻塞发送；由任务以 10 Hz 调用 tick()
//   - 0x0301 上限 30 Hz，所以每拍只发 2 个图层（轮转），整屏 300 ms 刷完
//   - 裁判离线显示 REF OFF，不把 UI 状态当作控制输入
namespace ui_dashboard
{
    /// 清掉 0~5 层并复位内部状态。启动时调用一次。
    void init();

    /// 创建独立的低优先级 UI 任务（20 Hz 刷新，每拍 1 个图层，阻塞发送）。
    /// UI 不能放在 500 Hz 底盘环里：60 字节阻塞发送要 5 ms，会打乱控制周期。
    bool startTask();

    /// 10 Hz 驱动：每拍刷新两个图层（轮转）。
    void tick(std::uint32_t now_ms);

    /// 链路自检：在固定位置画一行测试文字。客户端能看到就说明发送通路正确。
    void selfTest();

    void setEnabled(bool on);
    [[nodiscard]] bool enabled();

    /// 已发出的 0x0301 帧数 / 因 UART 忙被丢弃的帧数
    [[nodiscard]] std::uint32_t sentFrames();
    [[nodiscard]] std::uint32_t droppedFrames();
}
