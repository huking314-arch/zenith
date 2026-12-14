# 裁判系统自定义 UI 设计

## 设计原则

- UI 只显示状态，不参与功率控制。
- UI 发送使用 USART1 DMA，不能在 `chassis_task` 中阻塞发送。
- 图形更新频率控制在 10 Hz 左右，避免占满裁判系统交互带宽。
- 裁判系统离线时保留最后一帧或显示 `REF OFF`，不能把 UI 状态当作控制输入。

## 推荐布局

| 图层 | 内容 | 颜色含义 |
|---|---|---|
| 0 | `ZENITH` 标题和软件版本 | 白色 |
| 1 | `CAP ON  E:xx%  V:xx.x` | 绿色正常，红色掉线 |
| 2 | `P:xxx/xxxW`，实测功率/本地目标 | 黄色 |
| 3 | `MODE N/B/C`，常规/加速/登岛 | 蓝色或紫色 |
| 4 | `BUF:xx.xJ  REF:xxxW` | 黄色 |
| 5 | `SAFE`、`CAP OFF`、`REF OFF` | 红色 |

## 代码接口

`Users/modules/referee/referee_ui.hpp` 已提供 `drawText()` 和 `deleteLayer()`。
建议由独立的低频 UI 任务读取 `SuperCapState`、`PowerLimitState` 和
`RefereePowerState`，格式化上述短文本后分帧发送。图形创建、修改和删除
均复用 `0x0301`，不要在 500 Hz 底盘任务中直接调用。

## 验收重点

- `DATA[2]` 与 UI 显示的 `REF` 一致。
- `P` 显示的是 MCU 本地目标和超电实测功率，不把动态 `P_target` 写入控制帧。
- 超电掉线、低电量、裁判掉线时 UI 报警状态与功率安全策略一致。
