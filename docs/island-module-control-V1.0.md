# 登岛模块电控调研与接口设计 V1.0

日期：2026-12-04
板卡：达妙 DM-MC02（STM32H723VGT6，3 路 1 Mbps Classic CAN）
固件：`firmware`（整车版，`kOnlyMonitorSeenWheels = false`）

---

## 1. 目标与范围

为 2027 赛季重装机器人的**登岛机构**定义电控方案：总线选择、电机分配、控制模式、固件接口、安全策略与验收计划。

本文件只覆盖**登岛机构**（履带 + 腿关节），不涉及底盘麦轮与机械臂本体。

---

## 2. 硬件拓扑

### 2.1 总线选择：FDCAN3

| 总线 | 引脚 | 当前用途 | 登岛是否可用 |
|---|---|---|---|
| FDCAN1 | PD0 / PD1 | 机械臂 DM4310（`arm_task`） | ❌ 已占用 |
| FDCAN2 | PB5 / PB6 | 底盘 4×M3508/C620（1 kHz 组帧） | ❌ 已占用 |
| **FDCAN3** | **PD12 / PD13** | **空闲（预留）** | ✅ **采用** |

**选择理由**

1. 与底盘（CAN2）、机械臂（CAN1）完全隔离，互不抢占带宽
2. 登岛机构动作时若出现故障（短路、总线错误），不会连带底盘/机械臂
3. 调试时 `can_diag` 可单独观察 FDCAN3 的收发计数
4. 预留总线，接线不影响现有布局

### 2.2 接线要求

```
登岛电调（C620）
  CAN_H ──→ 板 PD12 (FDCAN3_RX)   ← 注意 H/L 与 RX/TX 的对应以实际电路为准
  CAN_L ──→ 板 PD13 (FDCAN3_TX)
  GND   ──→ 板 GND（必须共地）
  VCC   ──→ 独立电源（红线：严禁接板载可控电源）
```

| 项 | 要求 |
|---|---|
| 终端电阻 | 总线两端各 120 Ω（短线可只在电调端加） |
| 波特率 | 1 Mbps Classic（与底盘一致） |
| 共地 | 必须 |
| 供电 | 电调主电源独立，绝不接 DM-MC02 板载供电 |

---

## 3. 电机分配与 ID 规则

### 3.1 ID 规则：沿用底盘

底盘已确认的规则（右前=ESC1、左前=ESC2、左后=ESC3、右后=ESC4，右侧安装反向），登岛机构**完全沿用同一套编号**，便于记忆与代码复用。

| 位置 | 机构 | CAN3 上的 ESC ID | 组帧 |
|---|---|---|---|
| 右前 | 履带电调 | **1** | 0x200 第 0 槽 |
| 左前 | 履带电调 | **2** | 0x200 第 1 槽 |
| 左后 | 腿关节电机 | **3** | 0x200 第 2 槽 |
| 右后 | 腿关节电机 | **4** | 0x200 第 3 槽 |

> 说明：用户口径为“左前右前的履带电机、右后左后的腿关节电机，按底盘 ID 分配”。
> 即履带在**前部**（左前 / 右前），腿关节在**后部**（左后 / 右后）。

### 3.2 组帧：与底盘同构

沿用大疆 4 合 1 组帧：**每周期只发 1 帧 `0x200`，承载 4 个电机的电流**。

```
0x200 帧（8 字节）:
  [0..1] ESC1 电流 (int16 BE)
  [2..3] ESC2 电流
  [4..5] ESC3 电流
  [6..7] ESC4 电流
```

**好处**：与底盘 `DjiM3508Motor::flushBus(&hfdcan2)` 完全同构，代码可直接复用，1 kHz 下总线负载与底盘相同（1000 帧/秒）。

### 3.3 ID 冲突检查

| ID | CAN2（底盘） | CAN3（登岛） | CAN1（机械臂） |
|---|---|---|---|
| 1-4 | ESC1-4 | **登岛 1-4** | DM can_id 0x01 |
| 5 | — | 保留 | — |
| 6 | — | — | `probe_can1` 探针 |
| 7-8 | — | 可选扩展（0x1FF 组） | — |

**不同总线之间 ID 可重复**，不冲突。

---

## 4. 控制模式

| 机构 | 推荐模式 | 理由 |
|---|---|---|
| **履带**（前部） | **速度闭环** | 履带持续运转，速度环足以 |
| **腿关节**（后部） | **位置闭环**（到位即停） | 放下/收起是离散动作，需要准确角度 |

### 4.1 位置环实现（复用 `onwall` 的成熟做法）

```cpp
// 位置环串速度环，带最小爬行速度防堵转
float err = target_angle - measured_position;
float vel = err * kp;                      // kp ≈ 20
if (|vel| > max_rate) vel = ±max_rate;     // 限速

// 关键：最小爬行速度必须高于 M3508 起转门槛（0.6~0.8 rad/s）
if (vel > 0 && vel < 1.2f)  vel =  1.2f;
if (vel < 0 && vel > -1.2f) vel = -1.2f;

wheel.enable();
wheel.setSpeedRadPerSec(vel);
wheel.updateControl(dt);
```

到位判定：`|err| < 0.02 rad`（约 1.1°）→ 卸力。

---

## 5. 固件接口设计

### 5.1 新增模块

```
Users/modules/island/
  island_def.hpp      // 几何/角度/限幅常量
  island.hpp/.cpp     // IslandMechanism 类：持 4 个 DjiM3508Motor
```

### 5.2 类接口（草案）

```cpp
namespace island
{
    enum class Index : std::uint8_t { rightTrack = 0, leftTrack = 1, leftLeg = 2, rightLeg = 3 };

    struct Config
    {
        FDCAN_HandleTypeDef* can;          // &hfdcan3
        float track_max_rad_s      = 20.0f;
        float leg_retracted_rad    = 0.0f; // 收起角度
        float leg_extended_rad     = 1.6f; // 放下角度
        float leg_max_rad_s        = 6.0f;
        float leg_pos_deadband_rad = 0.02f;
    };

    void init(const Config& cfg);
    void poll();                                     // 1 kHz：采样 + 控制 + flushBus
    void setTrackSpeed(Index which, float rad_s);    // 履带速度
    void setLegTarget(Index which, float rad);       // 腿关节目标角度
    void stopAll();                                  // 全部卸力
    void extendLegs();                               // 放下
    void retractLegs();                              // 收起
}
```

### 5.3 任务与调度

| 项 | 方案 |
|---|---|
| 执行位置 | **`chassisTask` 内**（1 kHz）调用 `island::poll()`，避免新增任务与栈开销 |
| 组帧 | 每周期末尾调用一次 `DjiM3508Motor::flushBus(&hfdcan3)` |
| 优先级 | 受 `chassis_cmd` 的 `estop` 与 FAULT_SAFE 约束（故障时 `stopAll()`） |

> 备选：独立 `islandTask`（若后续控制逻辑复杂到影响底盘 1 kHz 节拍）。

### 5.4 Shell 命令（新增）

| 命令 | 作用 |
|---|---|
| `island` | 打印 4 个电机的在线/角度/速度/电流/温度/错误码 |
| `track <l|r> <rad_s>` | 设置左右履带速度 |
| `leg <l|r> up|down` | 腿关节收起/放下 |
| `leg <l|r> <rad>` | 腿关节转到指定角度 |
| `island_stop` | 全部卸力 |

### 5.5 共享状态（可选，供 UI/上位机）

```cpp
struct IslandState
{
    float track_rad_s[2];
    float leg_rad[2];
    float current_a[4];
    float temperature_c[4];
    std::uint8_t online_mask;
    std::uint8_t error_code[4];
    std::uint32_t timestamp_ms;
};
```

---

## 6. 安全与保护

| 场景 | 策略 |
|---|---|
| 任一电机掉线 | `stopAll()` + 蜂鸣器（沿用 C6 逻辑，`kOfflineTimeoutMs = 150`） |
| 过温 (>70 °C) | 该机构卸力 |
| 总线 bus-off | 受控重启（200 ms 持续 + 1 s 冷却），同底盘 |
| **急停 `estop`** | 登岛与底盘**同步卸力** |
| **C/N 档** | 底盘锁死时，登岛机构**同样锁死**（避免误触） |
| 腿关节到位 | 立即 `disable()`，不能持续出力顶死 |
| 腿关节堵转 | 位置环超时（3 s）→ 放弃 + 日志 |

### 优先级

```
① 急停 estop / C 档 / N 档 → 登岛卸力
② FAULT_SAFE（电机掉线/过温/总线）→ 登岛卸力
③ 正常指令 → 履带速度 / 腿关节位置
```

---

## 7. 测试与验收计划

### 7.1 硬件连通性

| 步骤 | 通过标准 |
|---|---|
| 只接 1 个电调上电 | `can_diag` 中 FDCAN3 `rx_msg` 稳定增长，`bus_off = 0` |
| 接入 4 个电调 | `island` 显示 `online_mask = 0xF`，`err = 0` |

### 7.2 功能

| 步骤 | 通过标准 |
|---|---|
| `track l 5` | 左履带正转，速度环实测约 5 rad/s |
| `track r -5` | 右履带反转 |
| `leg l down` | 左腿从 0 转到 1.6 rad，误差 < 0.03 rad，到位后卸力 |
| `leg l up` | 回到 0 rad |
| 左右腿同时动作 | 互不干扰 |

### 7.3 异常

| 步骤 | 通过标准 |
|---|---|
| 拔任一电调 CAN 线 | Shell 立即打印 `ESCx OFFLINE`，全部卸力，蜂鸣器响 |
| 插回 | 400 ms 内自动恢复 |
| 拨 C 档 | 底盘与登岛同时卸力 |
| `estop` | 同样全部卸力，`resume` 后恢复 |

### 7.4 带宽

| 项 | 预期 |
|---|---|
| CAN3 发送 | 1000 帧/秒（1 帧/ms，8 字节） |
| CAN3 接收 | 4000 帧/秒（4 电机 × 1 kHz 反馈） |
| 总线负载 | 4 电机反馈 + 1 组帧 ≈ 25~35%（1 Mbps），有余量 |

---

## 8. 风险与待定项

| # | 风险/待定 | 影响 | 应对 |
|---|---|---|---|
| 1 | **履带与腿关节是否都用 C620？** | 决定驱动类 | 待确认；若用 DM 电机需改协议 |
| 2 | 腿关节角度范围与机械限位 | 位置环可能顶死 | 需先标定，设置软限位 |
| 3 | 履带是否有编码器反馈 | 无反馈只能开环电流 | 待确认电机型号 |
| 4 | 登岛机构在底盘旋转（SPIN）时能否动作 | 四轮饱和 + 登岛同时耗电 | 建议禁止同时：SPIN 时锁登岛 |
| 5 | 供电总功率 | 8 个电调同时峰值可能超限 | 需实测电流预算 |
| 6 | 腿关节自锁 | 放下后是否需要持续出力维持 | 若需维持，注意发热 |

---

## 9. 实施顺序

```
① 硬件接线 + can_diag 确认 FDCAN3 通
② island_def.hpp / island.hpp/.cpp 骨架（4 个 DjiM3508Motor + flushBus）
③ chassis_task 里接 poll()，先只做"能转"
④ shell 命令 island / track / leg
⑤ 腿关节位置环（复用 onwall 的爬行补偿）
⑥ 保护联动（estop / C/N 档 / FAULT_SAFE）
⑦ 联调 + 带宽与电流实测
```

---

## 10. 与现有系统的接口一览

| 现有模块 | 交互方式 |
|---|---|
| `chassis_task` | 调用 `island::poll()`，传 `dt_s` |
| `chassis_cmd` | 读 `estop` 状态；可选新增 `setIsland*` 通道 |
| C6 保护 | 复用掉线/过温/总线检测逻辑（按 `hfdcan3` 独立统计） |
| Shell | 新增 `island` / `track` / `leg` 命令 |
| `state` | 可选发布 `IslandState` |
