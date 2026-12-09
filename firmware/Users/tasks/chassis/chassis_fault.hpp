#pragma once
// 底盘故障监控：ESC 掉线 / 过温 / CAN bus-off 检测与恢复。
// 调用 step() 一次每循环。返回 true 表示故障路径已处理，
// 调用方应执行 island::stopAll(); flushBus(); frame_sync(); continue;

#include "chassis_helpers.hpp"
#include "dji_m3508.hpp"
#include "state.hpp"
#include <cstdint>

namespace chassis_fault {

/// 执行一次故障监控迭代。
/// 返回 true  → 故障/恢复中，调用方应 island::stopAll() + flush + continue
/// 返回 false → 无故障，可继续正常驱动逻辑
bool step(FaultMonitor& monitor,
          motor::DjiM3508Motor (&wheels)[4],
          ChassisState& snapshot,
          std::uint32_t now_ms);

} // namespace chassis_fault
