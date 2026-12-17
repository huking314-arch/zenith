# Zenith 下位机固件 · DM-MC02

问题部分：26.12.04底盘部分在进行与图传遥控连接时出现了RPL解析栈溢出，初步解决方案是扩大RPL的的栈
26.12.10 c620电调调节反馈频率需要不接电机否则assistance根本识别不到（网上说usb-ttl成功率不高的原因可能就是没拔出电机）
26.12.17希望可以回收小陀螺急停产生的负功率给超电充电，否则在加速档只有底盘的情况下超电很快就用完了，可是为什么从vofa里面看电容容量每次急停回收的都微乎其微啊！！！重装不要停止转动啊！！！！

这份基线运行在达妙 DM-MC02（STM32H723VGT6）上。底盘组从 [chassis_task.cpp](Users/tasks/chassis/chassis_task.cpp) 接手四个麦轮，机械臂组从 [arm_task.cpp](Users/tasks/arm/arm_task.cpp) 接手关节反馈。上电后即可通过 USART10 检查传感器与总线：底盘只发零电流组帧，机械臂不发使能或运动帧。

> **供电红线：底盘和机械臂的主供电严禁走板载可控电源口。** DM-MC02 的 PMOS 输出限流：两路 24 V **每路 5 A**，一路 5 V **2 A**。电机和电调应使用独立、容量合适的动力供电。三路使能引脚在 GPIO 初始化时均置低，`power` 模块默认全关，不上电自启；Shell 只允许查询使能状态。

## 接线先查这张表

| 外设 | MCU 引脚或配置 | 基线用途 |
| --- | --- | --- |
| FDCAN1 | PD0 RX / PD1 TX；MessageRAMOffset = 0 | 1 Mbps Classic CAN；机械臂达妙关节 |
| FDCAN2 | PB5 RX / PB6 TX；MessageRAMOffset = 800 | 1 Mbps Classic CAN；底盘 M3508 / C620 |
| FDCAN3 | PD12 RX / PD13 TX；MessageRAMOffset = 1600 | 1 Mbps Classic CAN；预留，骨架未注册设备 |
| SPI2 | PB13 SCK、PC1 MOSI、PC2_C MISO；PC0 / PC3 片选 | BMI088 加速度计 / 陀螺仪 |
| TIM3_CH4 | PB1 | IMU 加热 PWM |
| SPI6 | PA7 MOSI、PC12 SCK | WS2812 灯带数据从 MOSI 输出 |
| TIM12_CH2 | PB15 | 蜂鸣器 PWM |
| OCTOSPI1 | PB2 CLK、PE11 NCS；PD11 / PB0 / PA3 / PA1 分别为 IO0–IO3 | W25Q64 外部 Flash，含 FlashDB 分区 |
| USART10（P15，4P） | PE2 RX / PE3 TX；115200 bps，8N1 | 日志与 WindShell 共用；接串口适配器时 TX、RX 交叉并共地 |
| UART7（P13，4P） | PE7 RX / PE8 TX；921600 bps，8N1；环形 RX DMA | VT03/VT13 图传链路，接收遥控数据和自定义控制器 `0x0302` 报文。**Pin 1 为可控 5 V，勿从外部倒灌。** |
| USART1（P10，3P） | PA9 TX / PA10 RX；115200 bps，8N1；环形 RX DMA | 预留裁判系统常规链路 |
| USB_OTG_HS | PA11 DM / PA12 DP | USB CDC；不是 Shell 入口，默认不推送 VOFA 数据 |
| TIM7 | 内部定时器，无外部引脚 | 已预留向 armTask 发节拍通知的中断回调；armTask 用 `osDelayUntil` 每 4 ms 唤醒，未启动 TIM7 中断 |
| 可控电源 | PC13：PWR_24V_2_EN；PC14：PWR_24V_1_EN；PC15：PWR_5V_EN | 高电平使能；注意 PC13 对应 **第 2 路** 24 V |

## 从任务入口找到驱动

```text
firmware/
├─ Core/           CubeMX 外设初始化、中断、FreeRTOS 任务与队列入口
└─ Users/
   ├─ tasks/       arm、chassis、remote、ins、heater、led、buzzer、shell、vofa
   ├─ modules/     remote 图传接收、电机、可控电源、BMI088、Flash、日志及指示器件的板级接口
   ├─ state/       任务发布快照，其他任务按类型读取
   ├─ cmd/         跨任务命令与 CMSIS 消息队列映射
   ├─ algo/        Mahony 姿态解算、三阶线性扩张状态观测器、摩擦补偿
   ├─ utility/     SeqBuf 等基础组件
   └─ 3rdparty/    随仓库提供的七个外部库
```

CubeMX 在 `Core/Src/freertos.c` 建立线程；链接时用任务库里的同名 C 入口替换弱实现。VOFA 库可编译但默认不链接，需要经 USB CDC 输出 IMU 四元数时再启用 `zenith_vofa_task`。

| 第三方库 | 在本工程中的用途 |
| --- | --- |
| flashdb | 通过 FAL 分区访问 W25Q64，Shell 用它读写持久化键值。 |
| frozen | 编译期固定容器和查找表，供需要静态映射的模块使用。 |
| gcem | 编译期数学函数，供观测器和摩擦补偿等算法使用。 |
| onepid | 可组合的 PID 控制器；供 C620 速度环和 IMU 温控使用。 |
| RPL | 协议包定义与序列化、反序列化，提供 remote 骨架所用的 VT03 和 RoboMaster 报文类型。 |
| ruckig | 带速度、加速度、加加速度约束的在线轨迹生成；机械臂组可接入，骨架未规划运动。 |
| windshell | 无动态分配的串口行编辑、类型化命令分发以及 DMA 环形缓冲区。 |

### 在同一条 CAN 上注册电机

三路均使用 **1 Mbps Classic CAN、11 位标准 ID**。达妙的 5 Mbps 升速逻辑已移除，达妙与 C620 可以混挂；混挂前要核对命令 ID、反馈 ID 和总线负载。四个 C620 的高频反馈已经占用相当一部分带宽，因此基线将两组电机分开。

1. **先构造这条总线上的所有电机，再调用一次** `motor::MotorBase::initBus(&hfdcanX)`。构造函数按接收 ID 注册；驱动以最小、最大注册 ID 配置硬件范围过滤器，再在中断里分发。每条总线的接收 ID 必须唯一。混挂时应由一个初始化入口负责整条总线，不要让两个任务分别抢先启动。
2. **底盘：按 ESC ID 1–4 对应数组下标 0–3。** 默认 P19 减速比为 3591/187。驱动在接收中断里自动解析 1 kHz 反馈；`feedback()` 给出输出轴位置（rad）、转速（rad/s）和电流（A），`extendedFeedback()` 给出转子多圈计数、温度及 C620 2025.11 版错误码。首次接线先核实轮位和正方向，再写麦轮逆解。
3. **每个底盘周期只在末尾发一次。** 基线不使能车轮；每个 1 ms 周期采样、写零电流、发布 `ChassisState`，然后调用一次 `DjiM3508Motor::flushBus(&hfdcan2)`。后续控制器可在明确使能后，将逆解轮速送入 `setSpeedRadPerSec`，再调用 `updateVelocityControl(0.001f)`；电流模式则直接用 `setCurrentA`。这两条路径都只更新各自的原子电流槽，不单独发帧。`flushBus` 每个已注册组发一帧：`0x200` 管 ID 1–4，`0x1FF` 管 ID 5–8。
4. **机械臂：先接一个关节验证反馈。** 示例在 FDCAN1 注册 `can_id = 0x01`、`master_id = 0x11` 的 `DmMotor`，只读取并发布到 `ArmState` 的关节 0。扩展到其他关节时，在启动总线之前注册各自的 ID。六轴共用 1 Mbps Classic CAN 时，每周期 6 帧发送、6 帧反馈；按 **250 Hz（4 ms）** 运行是 3000 帧/秒，约占总线带宽的 35%–40%。若提高到 1 kHz，所需带宽会超过 1 Mbps。

[状态定义](Users/state/state.hpp)是任务之间的接口。每种状态由一个任务用 `state::write(snapshot)` 发布，读端用 `state::get<ChassisState>()` 等接口取副本；`state::manipulate<T>(...)` 可用于单写者的局部更新。底盘和机械臂快照中的 `timestamp_ms` 是**发布时间**；判断是否收到近期反馈要看 `online_mask` 的对应位，不能把初始零值当成实测零位。

### 图传接收：底盘组解包，机械臂组解释关节目标

`remoteTask` 每 2 ms（500 Hz）从 UART7 的 512 字节环形 RX DMA 缓冲区取出新字节。[接收模块](Users/modules/remote/vt_remote.cpp)已完成 DMA 初始化和跨环尾数据拼接；目前只发布初始零值，两种快照均保持离线。

- **底盘组**负责 [`Users/modules/remote/`](Users/modules/remote/) 的 TODO：用 RPL 跨批次解析报文，将摇杆和拨轮归一化并应用死区，把开关、按键和键鼠输入映射到 `RemoteState`；将 `0x0302` 的 30 字节原样复制到 `CustomControllerState::payload`。两种快照都由 `remoteTask` 单独写入：只有对应的有效帧才更新 `last_rx_ms`、递增 `rx_count` 并置 `online`。每路独立判断 500 ms 超时，清零并发布离线快照。
- **读端**先检查快照的 `online` 再使用输入。底盘任务用 `state::get<RemoteState>()` 取遥控输入；机械臂组用 `state::get<CustomControllerState>()` 取原始载荷，自行解出六轴目标，在 4 ms 循环内接入 Hermite 插值和重力补偿。当前机械臂任务仍只发布反馈。

## 上板首检：先查状态，再做写入测试

保持动力电源断开，打开 USART10 串口终端，关闭本地回显。看到 `windshell> ` 后逐条输入命令，等提示符返回再发下一条。

| 输入示例 | 看什么 |
| --- | --- |
| `info` | 应显示 `Zenith Firmware on DM-MC02 (STM32H723VGT6)`。 |
| `power_status` | 默认 `24V_1=0 24V_2=0 5V=0`。这是 GPIO 使能锁存值，不是实测端口电压。 |
| `imu` | 加速度（m/s²）、角速度（rad/s）、四元数（w x y z）和欧拉角（pitch / roll / yaw，rad）。 |
| `can_diag` | 三路各一行，骨架的 `registered` 依次为 1、4、0。注册数不代表在线数；接上反馈源后连续查询，观察 `rx_irq`、`rx_msg` 是否增长。 |
| `buzzer 3 2 150` | 播放 3 号音两次，每次 150 ms。音号 1–7、次数 1–15、时长 1–511 ms。 |
| `kv_set demo ok` → `kv_get demo` → `kv_del demo` | 逐条执行，用临时键验证写入、读回和删除。值为不含空格的字符串。 |
| `flash_test` | **破坏性测试**：擦写 W25Q64 的 `0x007FE000–0x007FEFFF`（4 KiB，位于 `assets` 分区），检查擦除、整页和跨页读写。仅在确认该扇区可覆盖时执行。 |

`can_diag` 中 `tx_ok` 表示已成功提交到发送 FIFO，不代表电调已收到；`tx_fail` 为提交失败数。`rx_unknown` 增长说明接收范围中出现未注册的 ID。若 `bus_off` 置位或 TEC / REC（发送 / 接收错误计数）上升，结合 `lec`（最近错误码）检查动力侧供电、CAN 接线、终端电阻和波特率。只给控制板供电时，底盘零电流帧也可能因没有其他节点应答而出现发送错误。

## 构建、烧录与重新生成

在本目录执行（需要 CMake ≥ 3.22、Ninja、带 C++20 与 newlib-nano 的 Arm GNU 工具链）：

```sh
cmake --preset Debug && cmake --build --preset Debug
cmake --preset Release && cmake --build --preset Release
arm-none-eabi-size build/Debug/zenith_firmware.elf build/Release/zenith_firmware.elf
```

两种配置各有独立的 ELF 和 map 文件。通过 CMSIS-DAP 探针接 SWD，确认目标板和所选镜像后，用仓库的 [daplink.cfg](daplink.cfg) 烧录、校验并复位：

```sh
openocd -f daplink.cfg -c "program build/Debug/zenith_firmware.elf verify reset exit"
```

发布时把命令中的 `Debug` 改为 `Release`。烧录后先用 `info` 和 `power_status` 检查基线。

**CubeMX 二次生成必读：**

1. 从 [zenith_firmware.ioc](zenith_firmware.ioc) 修改配置，生成后检查差异。三路 FDCAN 共享 Message RAM，起始偏移按 **32 位字**计，分别是 **0 / 800 / 1600**；调整过滤器、FIFO 深度时，各路占用范围不可重叠。位时序以生成的 `fdcan.c` 为准：100 MHz ÷ 5 ÷ (1 + 15 + 4) = 1 Mbps。
2. 执行 `python3 fix_linker_memory.py`，确认 `USB_DEVICE/App/usbd_cdc_if.c` 的 `UserRxBufferHS` 和 `UserTxBufferHS` 均放在 `.RAM_D2` 且 32 字节对齐。脚本只修这两个缓冲区，不修链接脚本。
3. **保留自定义 [STM32H723XG_FLASH.ld](STM32H723XG_FLASH.ld)，不要覆盖为 CubeMX 默认脚本。** 同时保留启动汇编中将 `.itcm_text` 从 Flash 拷贝到 ITCM 的逻辑。检查 GPIO 初始电平、三路串口的波特率与环形 RX DMA、任务入口名和队列元素类型（`BuzzerCmd`、`ModeRequest`），再重新构建 Debug 与 Release。

## 两组如何并行开发

以 `firmware/main` 为共同基线。首次建分支时，两组分别在自己的检出目录执行：

```sh
git switch -c firmware/chassis firmware/main
```

机械臂组对应执行 `git switch -c firmware/arm firmware/main`；分支已存在时用 `git switch <分支名>`。底盘组负责 `Users/tasks/chassis/`，机械臂组负责 `Users/tasks/arm/`。新增共享状态字段、修改电机接口或调整 `.ioc` 前，先约定字段单位、ID 和外设归属，把公共改动单独合回基线，再由两组同步。提交前构建两种配置；板测记录注明所用总线、ESC / 关节 ID 和观察到的反馈。

## 默认开关状态与待调整项

上电默认值如下（除非另有说明，均在代码里硬编码）：

| 开关 | 默认 | 打开方式 | 说明 |
|---|---|---|---|
| 实测功率慢速外环 `outer` | **ON** | `outer on` / `outer off` | 单向修正，只往下压 0~+15 W |
| SC5 分段模型 | ON | — | 低段 <80 W、混合 80~100 W、高段 >100 W（按四轮总功率） |
| 超电自动模式 `cap_auto` | ON | `cap_auto on|off` | `P_target = DATA[2] + boost` |
| 裁判上限跟随 `cap_ref` | ON | `cap_ref on|off` | 只降不升，`DATA[2] = min(裁判, 50 W)` |
| 超电失联报警 `cap_alarm` | ON | `cap_alarm on|off` | |
| 提示音 `sound` | ON | `sound on|off` | |
| 位置保持 `poshold` | **ON** | `poshold on|off` | 松杆 + S 档时保持位置 |
| 航向保持跟随 S 档 `yaw_follow` | ON | `yaw_follow on|off` | |
| 航向保持 | **跟档位** | S 档自动开，其它档关 | `yawFollow=true` 时由 S 档（switch=2）自动开关；`yaw_follow off` 后由 `yaw_switch` 手动决定 |
| 超电使能 `cap_enable` | **ON** | 遥控左键（S 档）切换 或 `cap_set 0|1 <W>` | 上电自动发 enable 帧 |
| 档位 `cap_gear` | **常规档** | 暂停键 或 `cap_gear on\|off` | 整套预设切换，见下 |
| 台架模式 `bench` | OFF | `bench on` | 台架命令旁路遥控 |
| VOFA 输出 | OFF | `vofa on` | UART10，注意与日志共用 |
| 小陀螺 SPIN 子模式 | 关闭（CHASSIS） | 拨盘 zone 1 + 扳机 | 退出按右键（rbtn） |
| `kFaultOnRemoteLoss` | **false** | 改代码 | 遥控失联目前只停控，不进 FAULT_SAFE |

### 档位预设（SC8）

`cap_gear on|off`（或 S 档暂停键）统一切换整套参数，上电默认常规档：

| 档位 | 模式 / 目标 | 功率闭环 `outer` | 超电使能 |
|---|---|---|---|
| **常规档** `cap_gear off` | 自动：DATA[2] 50 + boost 50 → **P_target 100 W** | **ON** | ON |
| **加速档** `cap_gear on` | 手动：P_target 300 W（安全层裁剪/低缓冲后约 **196 W**） | **OFF（开环）** | ON |

`cap_boost` 仍可改常规档的加速量；`cap_power` / `cap_auto` 可手动覆盖（会脱离预设）。

加速档同时放开速度上限（按轮速 40 rad/s 折算）：

| 量 | 常规档 | 加速档 |
|---|---|---|
| 遥控平移满杆 | `kRemoteMaxLinearMps` 1.4 m/s | **3.04 m/s**（`kFastMaxLinearMps`） |
| 遥控自转满杆 | `kRemoteMaxYawRadS` 2.5 rad/s | **7.6 rad/s**（`kFastMaxYawRadS`） |
| 小陀螺 ω | `spin_rate` 设定值（≤7 rad/s） | **自动顶到轮速预算上限**（空载 7.6 rad/s） |

### 待以后调整

1. ~~**超电使能**~~：已改为上电默认使能（`g_enable{true}`）。遥控**左键（S 档）**仍可在 `[cap] supercap ON/OFF` 之间切换，shell `cap_set 0|1 <W>` 也可控制。
2. **遥控失联故障**：`chassis_def::kFaultOnRemoteLoss = false`。当前遥控失联只在
   `chassis_remote` 层按 100 ms 数据时效判定 `remote.online=false`（停控 + 需重新解锁），
   不会进入 FAULT_SAFE。是否改为进故障保护以后再定。
3. **摇杆失联/急停/故障后解锁**：必须摇杆回中、松开按键、切到 C/N 档再回 S 档，不会继承此前的
   SPIN 小陀螺状态；台架模式需显式 `bench on`。
