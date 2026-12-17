# SC0 修改方案：C620 反馈降至 500 Hz 与底盘闭环迁移

日期：2026-12-10
关联：`docs/island-module-control-V1.0.md`、`firmware/README.md`、`firmware/Users/modules/chassis/chassis_def.hpp`

---

## 0. 结论摘要

| 项 | 结论 |
|---|---|
| 是否"必须"降频 | **不是硬上限，而是余量取舍**。1 kHz 时 CAN2 约 59%，加上超电 3.5% 与登岛 ~5% 会到 67%，错误帧/重传一来就没有回旋空间 |
| 500 Hz 是否安全 | 角度展开余量 60%（0.31 圈 vs 0.5 圈门槛）；速度环采样仍比机械时间常数快 5~10 倍 |
| **前置条件** | **已确认可改**：手册（C620 说明书 V1.01 第 17 页）写明"发送频率默认 1 kHz，可在 RoboMaster Assistant 内修改"。手册未列出可选档位，需现场读取 |
| 控制环是否也要降 | **必须**。PID 的 I/D 项按 `dt` 缩放（`onepid/PidController.hpp:167`），控制环 1 kHz + 反馈 500 Hz 会让积分时间尺度错乱、等效 Ki 翻倍 |
| 代码改动量 | 3 个文件约 60 行 + 1 个可选观测增强；无架构改动 |
| 是否影响登岛/超电 | SC0 不含它们的代码，但**登岛 ESC ID 必须从 1–4 改成 5–8**，否则与底盘撞 ID |

---

## 1. 前提验证（P0）—— 已确认：可改

### 1.1 手册结论

来源：《RoboMaster C620 无刷电机调速器使用说明 V1.01》英文版第 17 页，
"CAN Communication Protocol / Speed Controller Feedback Message Format" 下方：

> **Sending frequency**
> **1KHz by default (can be changed inside RoboMaster Assistant)**
> Rotor mechanical angle value range 0 ~ 8191 (corresponding mechanical angle range: 0 ~ 360°)
> Expressed rotor speed value unit rpm
> Expressed motor temperature unit °C

即：**默认 1 kHz，可在 RoboMaster Assistant 内修改**。SC0 的前提成立，不需要准备替代架构。

### 1.2 但手册没写可选项有哪些

手册只说明"可改"，没有列出可选档位（500 Hz？2 kHz？），需要现场在 Assistant 里读出来并记录。
验收时以**实测帧率**为准，不以界面上写的数字为准（§6.1）。

### 1.3 现场确认清单（改第一台时顺手记下来）

| 项 | 记录值 |
|---|---|
| RoboMaster Assistant 版本 | |
| 该选项在界面里的名称（中文 / 英文） | |
| 可选档位列表 | |
| 写入后是否需要断电重启生效 | |
| C620 固件版本 | |

---

## 2. 总线账（复核方案里的数字）

### 2.1 单帧开销

标准帧、11 位 ID、8 字节数据（C620 帧格式）：

```
SOF 1 + ID 11 + RTR 1 + IDE 1 + r0 1 + DLC 4 = 19
数据 64
CRC 15 + delim 1 + ACK 2 + EOF 7 = 25
帧间 IFS 3
------------------------------------------------
无位填充 = 111 bit；典型位填充 6~9 bit → 约 118 bit
```

1 Mbps 下 → **单帧约 118 µs**，理论上限 ≈ 8500 帧/秒（方案里写的 7500–8000 偏保守，更安全）。

### 2.2 三种配置的负载

| 配置 | 指令帧/秒 | 反馈帧/秒 | 合计帧/秒 | 总线负载 |
|---|---|---|---|---|
| **现状：C620 1 kHz** | 1000 | 4000 | 5000 | **≈59%** |
| SC0：C620 500 Hz | 500 | 2000 | 2500 | **≈29%** |
| SC0 + 超电（100 发 / 200 收） | +100 | +200 | 2800 | ≈33% |
| SC0 + 超电 + 登岛（4 轮 @100 Hz 反馈、25 Hz 指令） | +100 | +400 | 3300 | ≈39% |

方案里"1 kHz 单底盘 63%"与我们算的 59% 是同一量级（差别在位填充假设），结论一致。

### 2.3 一个方案没提的视角：仲裁优先级

CAN 是**按 ID 仲裁**的，ID 越小优先级越高：

| 报文 | ID | 优先级 |
|---|---|---|
| 底盘指令 | 0x200 | 高 |
| 底盘反馈 ESC1–4 | 0x201–0x204 | 高 |
| 登岛反馈（改 5–8 后） | 0x205–0x208 | 中 |
| 登岛指令 | 0x1FF | 中 |
| 超电 | 待确认（**必须避开 ≤0x204**） | 低 |

所以即使负载升到 65%，**底盘报文仍然优先抢到总线**，被延迟的是超电/登岛。这削弱了"必须降频"的紧迫性，但反过来也说明：**超电的 CAN ID 必须确认在 0x205 以上**，否则它会插到底盘前面，那才是真正的隐患。

---

## 3. 为什么 500 Hz 对 M3508 安全

### 3.1 多圈角度展开（唯一的硬约束）

`dji_m3508.cpp:14,59-60`：

```cpp
constexpr int ticks_per_turn = 8192;
if (delta >  ticks_per_turn / 2) delta -= ticks_per_turn;   // 门槛 = ±4096 ticks = 半圈
```

| 采样周期 | 满速转子转速 | 每周转数 | 与半圈门槛比较 |
|---|---|---|---|
| 1 ms | 9250 rpm = 154 转/秒 | 0.154 圈（1261 ticks） | 余量 69% |
| **2 ms（500 Hz）** | 同上 | **0.308 圈（2523 ticks）** | **余量 38%**（安全） |
| 5 ms（200 Hz） | 同上 | 0.77 圈（6309 ticks） | **超门槛，会丢圈** |

结论：方案里"不可再降到 200 Hz"的判断是对的，公式也正确。
补充一点：**转速不受此约束**——`speed_rad_s` 来自 C620 自报的 rpm 字段，不是差分的，所以只有 `position_rad`（`wheelhold` / `onwall` 依赖）受采样率限制。

### 3.2 速度环

M3508 + 19.2 减速箱，输出轴机械时间常数在 10 ms 量级；2 ms 采样仍有 5 倍以上裕量，C620 内部电流环远快于此。**Kp/Ki/Kd 不需要按比例改**，因为：

```cpp
// onepid/PidController.hpp:167
ITerm += Ki * error * dt;                  // 积分按秒计
D = (error - prev_error) / dt;             // 微分按秒计
```

Ki/Kd 是**按秒**定义的量，换成 2 ms 后行为不变。**但**：

- `Kd` 的噪声放大与 `dt` 反比 → 本工程速度环 `Kd = 0`，不受影响；航向补偿若以后加 Kd 要注意
- 环路纯延迟从 1 ms 变 2 ms，相位滞后增加 → 若出现轻微超调，**优先降 Kp，不要动 Ki**

### 3.3 为什么控制环也必须降到 500 Hz

这是方案里最容易误解的一点。假设保留 1 kHz 控制环、只让反馈降到 500 Hz：

- 同一个反馈样本会被用两次，但 `dt` 每次都给 1 ms
- 积分项实际按 1 kHz 累积，而反馈更新只有 500 Hz → **等效 Ki 翻倍**，稳态会超调/振荡
- 同时多发一倍的无意义指令帧（+500 帧/秒）

所以"控制频率 == 反馈频率"是这一阶段的设计约束。

---

## 4. 固件改动清单

### 4.1 `chassis_def.hpp`：节拍常量

```cpp
// 控制/发送周期：与 C620 反馈频率一致（SC0 起 500 Hz = 2 ms）。
// 注意：不能比反馈慢一半以下，否则 trackAngle() 的半圈展开会丢圈；
// 也不能比反馈快，否则 PID 的 dt 与反馈周期不一致，等效 Ki 翻倍。
constexpr std::uint32_t kPeriodTicks = 2;
constexpr std::uint32_t kPeriodMs    = kPeriodTicks;     // FreeRTOS tick = 1 ms
constexpr float         kPeriodS     = kPeriodMs * 0.001f;
constexpr float         kControlHz   = 1000.0f / kPeriodMs;
```

保留 `kMaxDtS = 0.020f`（现在是标称值的 10 倍，仍然只在卡顿时生效）。

### 4.2 `chassis_task.cpp`：改用绝对时刻固定节拍

> **实施状态（2026-12-10）**：§4.1 / §4.2 / §4.3 已按本文落地，Debug 与 Release 双配置编译通过。
> - `kPeriodTicks = 2`，`kPeriodMs/kPeriodS/kControlHz` 派生
> - `frame_sync()` 改为 `osDelayUntil` 绝对节拍（落后一拍重新对齐，不追赶）
> - `ChassisState` 增加 `rx_count[4]` / `feedback_hz[4]` / `dt_ms` / `loop_hz`
> - `chassis` 命令输出每轮 `hz=` 与 `loop: dt=… (… Hz)`
> - 新增 `can_rate` 命令：清零统计 → 等 1 s → 打印，一屏读出验收数字
>
> 实测前提已确认：四台电调反馈均已为 500 Hz（`rx≈2027/s`、`online=0xF`、`err=0`）。
> 待硬件复验：改后应变为 `tx≈500/s`、`rx≈500/s`（单台）/ `≈2000/s`（四台）。

现状（`chassis_task.cpp:74`）：

```cpp
const auto frame_sync = [] { osDelay(chassis_def::kPeriodMs); };
```

问题：`osDelay` 是"相对延时"，每周期把唤醒时刻往后推，长期有累积漂移；且过载后会试图"追赶"。

改为：

```cpp
// 固定节拍：用绝对 tick 累加，避免 osDelay 的累积漂移；
// 落后超过一拍时重新对齐，绝不追赶（追赶会造成连续短周期）。
std::uint32_t next_tick = osKernelGetTickCount() + chassis_def::kPeriodTicks;
const auto frame_sync = [&next_tick]
{
    next_tick += chassis_def::kPeriodTicks;
    if (static_cast<std::int32_t>(osKernelGetTickCount() - next_tick) > 0)
        next_tick = osKernelGetTickCount() + chassis_def::kPeriodTicks;
    osDelayUntil(next_tick);
};
```

三条早退路径（急停 / 故障 / 遥控锁定）都调用 `frame_sync()`，改造后自动一致。

### 4.3 反馈频率观测（验收要用，约 30 行）

验收标准要求"每台电调 500 帧/秒"，现有 `chassis` / `can_diag` 只给**累计计数**，需要两次采样相减。加两处小改动让它可以一次读出：

- `state.hpp`：`ChassisState` 增加
  ```cpp
  std::array<uint32_t, 4> rx_count;      // 累计反馈帧数（来自 MotorFeedback.rx_count）
  std::array<uint16_t, 4> feedback_hz;   // 1 s 窗口统计的实际反馈频率
  ```
- `chassis_task.cpp` 采样段：`snapshot.rx_count[i] = fb.rx_count;`，并用 1 s 窗口算 `feedback_hz`
  （窗口到点才更新，中间保持上次值，避免每周期抖动）
- `cmds_chassis.cpp::cmd_chassis`：每行末尾追加 `rx=%u hz=%u`

这样 `chassis` 一次输出就能核对 4 台是否都是 500 Hz。

### 4.4 `cmds_system.cpp::cmd_can_diag`（可选）

增加 `can_diag rate` 形式：内部采样 1000 ms 再打印增量（期间 shell 命令暂停约 1 s）。不加也可以，`can_diag` 打两次隔 10 s 相减同样满足验收。

> 参数个数是编译期固定的（`windshell` 按 arity 精确匹配），所以要么新命令名 `can_rate`，要么改成无参数命令内部循环采样。**建议新增 `can_rate`**，不动现有 `can_diag`。

### 4.5 明确不改的东西

| 项 | 为什么不改 |
|---|---|
| `kOfflineTimeoutMs = 150` | 500 Hz 下等于 75 帧，仍然足够；不需要跟着减半 |
| `kFaultGraceMs / kRecoverStableMs / kBusDiagPeriodMs` | 全部基于 `osKernelGetTickCount()` 毫秒，与循环频率无关（`chassis_fault.cpp:99,134`） |
| 速度环 / 电流环 PID 参数 | §3.2：Ki/Kd 按秒定义，不随 dt 变 |
| `kMaxDtS` | 仍然远大于 2 ms |
| 麦轮逆解、小陀螺、onwall、wheelhold | 与频率无关 |
| `island` 模块 | 不在 SC0 范围（见 §8） |

---

## 5. 硬件操作：逐台把 C620 降到 500 Hz

> 依据《C620 使用说明 V1.01》第 6、9、10、12 页整理。

### 5.1 准备

- **RoboMaster Assistant**（DJI 官网 RoboMaster 设备页下载）
- 调参线走 **PWM 口**（3 线，随盒附带的 PWM 线）：
  - 黑 = GND，灰 = TX，白 = PWM/RX
  - 中间接 **DJI TAKYON Updater**（或兼容的 USB 转串口）到电脑
- 电池 + 一台 M3508（**空载、可靠固定**）
- 不要接其他 FTDI 设备（另一个 DJI Updater、FTDI USB 适配器、开发板等会造成识别失败）

### 5.2 安全规范（手册明确写了的，比原方案更硬）

1. **CAN 线和 PWM 线绝对不能同时插**——手册原文：
   "DO NOT plug in the CAN cable and the PWM cable simultaneously, as the motor may lose control."
   调参期间 CAN 线必须拔掉（也就自然满足"底盘任务不会给这台电调发指令"）
2. **切换信号模式必须断电**：上电时锁定的输入模式在运行中不能改
3. 电机**必须空载**；位置传感器校准期间电机会自转，**不要触碰**
4. 每次只接一台，改完立刻断电，写下记录表
5. 改完必须**断电重启**再上 CAN 验证——手册要求改 ID/参数后断电重启

### 5.3 逐台流程

| 步骤 | 动作 | 记录 |
|---|---|---|
| 1 | 拔掉 CAN 线，接 PWM 调参线 → Takyon Updater → PC | USB 设备名 |
| 2 | 电池上电，打开 Assistant，确认识别到电调 | 固件版本、当前 ESC ID |
| 3 | 点 **Settings**，找到反馈频率项，读出可选档位 | 档位列表 |
| 4 | 选 500 Hz，写入 | 是否提示成功 |
| 5 | 断电 5 s，重新上电，再读一次 | 确认仍是 500 Hz（防掉电恢复） |
| 6 | 拔调参线，恢复 CAN 接线，进 `can_diag` 验证单台 500 Hz | 见 §6.1 |
| 7 | 换下一台，重复 | ESC ID 1→2→3→4 |

### 5.4 记录表（填完归档到 `docs/c620-config-memo.md`）

| ESC ID | 固件版本 | 原反馈频率 | 改后 | 写入成功 | 断电重启后 | 备注 |
|---|---|---|---|---|---|---|
| 1 | | 1 kHz | 500 Hz | | | |
| 2 | | | | | | |
| 3 | | | | | | |
| 4 | | | | | | |

### 5.5 手册提供的其他可用手段（备忘，SC0 不用）

- **ESC ID = SET 按钮连按次数**（1~8 次，静置 3 秒自动保存，需断电重启）
- **Quick ID Setting**：所有电调上电后，长按任意一个 SET 直到全部绿灯，然后按你希望的顺序手动转动每个电机 ≥180°，第一个转的自动成为 ID 1，依次到 8
- **温度保护开关**：也在 Assistant 里（手册第 12 页脚注），默认行为是 ≥125 ℃ 报警并切除输出
- **电机位置传感器校准**：长按 SET 直到绿灯快闪，电机自转完成校准（换电机或换电调后必做）

---

## 6. 验收流程

### 6.1 逐台确认反馈帧率（改完一台立刻做）

```
红1> can_diag        # 记下 FDCAN2 rx_msg
（等 10 s）
红1> can_diag        # 再记
```

判定：`Δrx_msg / 10 ≈ 500`（只接了这台时）；4 台全改完后 `≈ 2000`。
改造完成后用 `chassis` 命令一次看全 4 路：

```
红1> chassis
  ESC1 ... hz=500 rx=12345
  ESC2 ... hz=500 ...
```

### 6.2 控制节拍确认

- `measureDt()` 的实测值应在 0.0020 s ±0.0002（`motor_vel` 奔跑时用 `chassis` 观察）
- `can_diag` 的 `Δtx_ok / 10 ≈ 500`（4 轮都在线时一条 0x200 帧/周期）

### 6.3 底盘闭环复验（手推 + 落地）

| 项 | 判据 |
|---|---|
| 前进 / 横移 | 起步不发冲，方向正确 |
| 小陀螺（SPIN） | 转速稳定，四轮无节奏性抖动；**这是角度展开最危险的工况，必测** |
| Yaw 航向保持 | 直行 5 m 偏差与 1 kHz 时相当 |
| 拔线保护 | 拔任一 C620 信号线，150 ms 内进 FAULT_SAFE + 蜂鸣 + 红灯 |
| 掉线计时 | `chassis` 里 `fault_healthy_ms`、`age` 数值合理（不是 2 倍/一半） |
| 高速后位置保持 | 满速跑 5 s 后松开摇杆，`wheelhold` 的目标角不出现 8192 ticks 的整数倍跳变 |

最后一项是 500 Hz 的关键回归点：如果控制器还能在满速下手动 `wheelhold`，总圈数错了会立刻表现为"车轮往一个方向转一大圈"。

### 6.4 构建

- Debug / Release 双配置各干净构建一次，`-Wall` 零 warning
- 记录 RAM / FLASH 占用变化

---

## 7. 风险与回滚

| 风险 | 影响 | 处置 |
|---|---|---|
| ~~C620 不支持改反馈频率~~ | ~~SC0 全部收益消失~~ | **已排除**：手册确认可改（§1.1）；但可选项待现场读取（§1.2） |
| 500 Hz 下速度环轻微超调 | 手感变软/抖动 | 先降 Kp 10~20%，Ki 不动 |
| `wheelhold` 满速后角度错乱 | 车轮突然大角度回正 | 验收 §6.3 最后一项必测；必要时在 `wheelhold` 进入前先 `resetZero()` |
| 掉电后 C620 恢复 1 kHz | 总线负载悄悄回到 59% | 每台改完断电复验（§5.3 步骤 3），记录表留档 |
| 超电 CAN ID 与底盘冲突 | 底盘报文被插队 | 接入前先 `can_diag` 扫 ID 范围，确认 ≥0x205 |

**回滚**：`chassis_def::kPeriodTicks` 改回 1 并重建即可把控制环恢复 1 kHz；C620 侧把反馈频率改回 1 kHz。两边必须同时回滚，不允许"1 kHz 控制 + 500 Hz 反馈"的组合（§3.3）。

---

## 8. 不在 SC0 范围但与之冲突的事（提前决策，避免返工）

SC0 的架构前提是"底盘相关节点全部汇聚 FDCAN2"，现有代码与之冲突：

1. **登岛模块还在 FDCAN3，ESC ID 1–4**
   `island_motor_def.hpp:25` → `kCanBus = &hfdcan3`；`:29-32` → ESC ID 1/2/3/4。
   移到 CAN2 后与底盘 ESC ID 1–4 **直接撞 ID**（同一条总线上两套 0x200/0x201–0x204）。
   → 必须把登岛 ESC 的 ID 改成 **5–8**（反馈 0x205–0x208、指令 0x1FF）。驱动已支持 1–8（`dji_m3508.cpp:22`）。

2. **一条总线上只能有一个"发送者"**
   `DjiM3508Motor::flushBus()` 会把低组 0x200 和高组 0x1FF 都发一遍。
   底盘任务和登岛模块如果都调用 `flushBus(&hfdcan2)`，0x1FF 会被发两次（带宽浪费 + 语义混乱）。
   → 建议：**只有 chassis_task 调用 `flushBus(&hfdcan2)`**，登岛模块只填电流槽不自己发帧。

3. **FDCAN3 让给车头 LBC3**
   与 `island` 的 `stopAll()` 急停路径、`docs/island-module-control-V1.0.md` 的总线表都要同步修订。

这三条建议放进 SC1 的开工前置条件，**本次不动代码**。

---

## 9. 建议的实施顺序

```
P0  §1 前提确认 —— 已完成（手册确认可改，档位现场读取）
P1  §4 固件改造（3 文件）+ Debug 构建        ← 现在可以开工
P2  §5 逐台改 C620 → 每台立刻 §6.1 验证
P3  §6.2-6.3 闭环与手感复验，SPIN + 高速 wheelhold 必测
P4  §6.4 Release 构建，§5.4 记录表归档
```
