#pragma once

#include <cstdint>


// All chassis parameters that are worth touching by hand live here.
//
// Everything is constexpr, so changing a value and rebuilding is enough: no
// shell command, no flash write. Values can also be overridden at runtime from
// WindShell (speed_pid / current_pid / speed_limits / cascade /
// drive / selftest), which is handy for tuning; this header holds the defaults.
namespace chassis_def
{
    // ---------------------------------------------------------------- geometry
    // Wheel radius in metres (half of the measured outer diameter).
    // A 76 mm mecanum wheel gives 0.076.
    constexpr float kWheelRadiusM = 0.076f;

    // Distance from the chassis centre to the front axle, in metres.
    // Half of the front-to-rear wheel spacing.
    constexpr float kHalfWheelbaseM = 0.200f;

    // Distance from the chassis centre to the left wheel line, in metres.
    // Half of the left-to-right wheel spacing.
    constexpr float kHalfTrackM = 0.200f;

    // Per-wheel direction, indexed by ESC ID - 1 (= wheels[] order).
    //
    // Wiring on this robot: ESC1 = right front, ESC2 = left front,
    //                       ESC3 = left rear,  ESC4 = right rear.
    //
    // A wheel mounted mirrored (or wired with two phases swapped) turns the
    // wrong way. Instead of rewiring, set its entry to -1.0f.
    //
    // Bench result: with all +1, ESC1 and ESC4 (the whole right side, both motors
    // are mounted mirrored) spun backwards for a forward command, so they are
    // inverted here. Everything downstream works in "positive = drives the
    // chassis forward" and this table is the only place that knows about the
    // physical mounting.
    constexpr float kWheelDirection[4] = {
        -1.0f, // ESC 1  right front (mirrored)
        +1.0f, // ESC 2  left front
        +1.0f, // ESC 3  left rear
        -1.0f, // ESC 4  right rear (mirrored)
    };

    // Upper bound for a single wheel's speed target (rad/s). A combined command
    // above this is scaled proportionally for all four wheels, so the chassis
    // keeps its direction instead of skewing. M3508 tops out near 460 rpm =
    // 48 rad/s on the output shaft; 40 leaves margin.
    constexpr float kMaxWheelRadS = 40.0f;

    // ------------------------------------------------------------- remote drive
    // Full-stick translation speed (m/s) and yaw rate (rad/s) while the remote is
    // in a driving position. Keep these low until the wheel directions have been
    // verified on the bench.
    // 平移满杆速度：1.0 偏保守（整车负载下推起来"没力气"），提到 1.4。
    constexpr float kRemoteMaxLinearMps = 1.4f;
    constexpr float kRemoteMaxYawRadS = 2.5f;

    // VT13/VT03 switch position that means "safe: motors off". Position 0 is the
    // default (up) position on the transmitter.
    constexpr std::uint8_t kRemoteSafeSwitch = 0;

    // 上电时哪个档位默认开启航向补偿。手册：C=0、N=1、S=2。
    constexpr std::uint8_t kRemoteYawOnSwitch = 2;

    // 只有这个档位允许底盘运动（S）。C 档是保护，N 档留给机械臂，
    // 两者都必须让底盘卸力，否则操作机械臂时推摇杆车会乱动。
    constexpr std::uint8_t kChassisSwitch = 2;

    // 键鼠模式的转向角速度：鼠标只有 ±1 两档，用摇杆的 2.5 rad/s 会觉得太慢，
    // 这里给更高的上限让转向跟手感更好。
    constexpr float kKeyboardMaxYawRadS = 5.0f;

    // 小陀螺模式：自转角速度，以及平移降额（旋转+平移易让四轮饱和）
    //
    // 轮速余量：纯自转时 |v_wheel| = (kHalfWheelbaseM + kHalfTrackM) / kWheelRadiusM × Ω
    //           = 0.4 / 0.076 × Ω = 5.26 × Ω
    //   Ω = 3.0 → 15.8 rad/s（39%）   Ω = 4.5 → 23.7（59%）
    //   Ω = 5.5 → 28.9 rad/s（72%）   Ω = 6.0 → 31.6（79%）
    // kMaxWheelRadS = 40，超出时麦轮逆解会整体等比缩放（平移会跟着被压）。
    //
    // 这里是 **最慢角速度**（bias 模式的下限，也是 const 模式的值）。
    // 小陀螺最怕"转慢的那一刻被瞄准"，所以下限必须够快，不能靠幅值往上加。
    constexpr float kSpinRateRadS = 4.5f;

    // 小陀螺时平移不再固定降额，改为"按轮速预算动态分配"（见下面 kSpinBudget*）：
    //   没有平移指令 → 自转吃满速度
    //   有平移指令   → 自动压低自转，把轮速余量让给平移，保证平移瞬时响应
    // 1.0 = 平移不打折；<1.0 会额外再压平移（旧行为是 0.6）
    constexpr float kSpinTranslateScale = 1.0f;

    // 平移优先的轮速分配（C5）：平移打杆时自转要**让路**，但不能让到"转太慢被瞄"。
    // 分配顺序：
    //   1) 先收窄正弦起伏（下限不变，只把 amp 压小）
    //   2) 起伏压到 0 还超预算 → 允许自转降到 rate 以下
    //   3) 但绝不低于 kSpinMinRadS（生存底线，宁可让平移被等比缩放）
    // budget = kMaxWheelRadS × kSpinWheelBudgetRatio
    //   自转还能用的轮速 = budget - (|vx| + |vy|) / kWheelRadiusM
    //   自转上限        = 余量 / ((kHalfWheelbaseM + kHalfTrackM) / kWheelRadiusM)
    // 满杆平移 1.4 m/s 时余量 21.6 rad/s → 上限 4.10 rad/s，被 4.5 的下限兜住，
    // 于是四轮需求 42.1 > 40，逆解等比缩放约 5%（平移 1.33 m/s、自转 4.28）。
    constexpr float kSpinWheelBudgetRatio = 1.0f;
    // 自转下限（rad/s）：低于它宁可让平移被缩放，也不接受"慢到被瞄"。
    constexpr float kSpinMinRadS = 4.5f;
    // 自转加速斜率上限（rad/s²）。减速立即生效（给平移让路要快），加速才限斜率，
    // 避免松手瞬间转速突跳被当成冲撞。
    constexpr float kSpinRateSlewRadS2 = 20.0f;

    // 正弦小陀螺（哨兵式"变速旋转"）：
    //   sine 模式  ω = A·sin(2πft)                      —— 来回摆动，ω 周期性过零（会停住）
    //   bias 模式  ω = rate + A·(1 + sin(2πft)) / 2     —— 在 [rate, rate+A] 之间起伏，**不过零**
    // 4.5 + 1.0 → 4.5..5.5 rad/s，峰值轮速 28.9 rad/s（72%），留 11 rad/s 给平移。
    constexpr float kSpinSineAmpRadS = 1.0f;
    constexpr float kSpinSineFreqHz  = 0.5f;
    // 0 = 恒速，1 = 纯正弦摆动，2 = 偏置正弦。Shell: spin_wave const|sine|bias
    constexpr std::uint8_t kSpinWaveDefault = 2;


    // 反馈超时：超过这个时间没有收到 C620 回帧就判定该轮掉线。
    // 1 kHz 反馈下 150 ms 约等于丢掉 150 帧，既不会误判也不会迟钝。

    // 上电宽限期：这段时间内不做故障判定。四个 C620 上电到开始回帧有几百毫秒，
    // 不加宽限的话每次上电都会先闪一下红灯、响两声，属于误报。
    constexpr uint32_t kFaultGraceMs = 1200;
    constexpr uint32_t kOfflineTimeoutMs = 150;

    // 温度上限（摄氏度）。C620 自己会在 125 度报 OverHeat125，这里留出余量
    // 提前降级。
    constexpr float kMaxTemperatureC = 70.0f;

    // 恢复防抖：必须连续健康这么久才退出 FAULT_SAFE，避免接触不良时来回跳。
    constexpr uint32_t kRecoverStableMs = 400;

    // 报警节流：两次蜂鸣之间至少间隔这么久，避免刷爆蜂鸣器队列。
    constexpr uint32_t kAlarmPeriodMs = 1000;

    // 总线诊断的采样周期（每 N 个控制周期查一次，1 kHz 下 10 ms 一次）。
    constexpr uint32_t kBusDiagPeriodMs = 10;

    // 是否把"遥控器断联"算作故障。图传解析目前是骨架版，RemoteState 永远
    // offline，所以默认关闭；C2 重做完再打开。
    constexpr bool kFaultOnRemoteLoss = false;

    // 只对"上电后曾经上线过"的轮子做掉线检测。
    //
    // true  = 台架单电机调试：没接的轮子不算故障，接过之后再拔掉仍然报警。
    // false = 严格模式：任何一路没有反馈就立刻 FAULT_SAFE（实车全场用这个）。
    //
    // 实车四个电机都接过之后，两种设置的行为完全一致（拔任何一个都会报），
    // 差别只在"从未上线的通道"是否算故障。
    constexpr bool kOnlyMonitorSeenWheels = false;

    // STM32H7 的 FDCAN 在 bus-off 后由硬件自动恢复（等 128 次 11 位隐性位），
    // 但节点长期离线时可能一直恢复不了，所以任务层再做一次受控重启兜底：
    // bus-off 持续超过这个时间就 HAL_FDCAN_Stop + Start 一次。
    constexpr uint32_t kBusOffRestartMs = 200;
    // 两次受控重启的最小间隔，避免反复 Stop/Start。
    constexpr uint32_t kBusOffRestartCooldownMs = 1000;


    // 故障时红色与熄灭交替的周期（半周期）。
    constexpr uint32_t kFaultLedBlinkMs = 250;

    // 麦轮直行/横移时受力不对称，车体会慢慢偏航。开了航向补偿后，用 IMU 的
    // yaw 锁定目标航向，偏差转成补偿角速度叠加到 vw。
    //
    // 上电默认关闭：必须先在 VOFA+ 里确认"IMU yaw 增大 == 底盘逆时针转"，
    // 否则补偿方向是反的，会把车越纠越偏。确认后用 "yaw on" 打开。
    constexpr bool kYawCompDefaultOn = false;  // 上电由档位决定（S 档开启）

    // 角度 P：rad 偏差 -> rad/s。给 2.0 时 0.1 rad 偏差产生 0.2 rad/s 回正。
    constexpr float kYawKp = 2.0f;
    // 角速度 D：抑制超调，用陀螺 z 做阻尼。
    constexpr float kYawKd = 0.05f;
    // 补偿角速度限幅，避免"抢方向"。
    constexpr float kYawMaxComp = 1.5f;
    // 主动自转死区：|vw_cmd| 超过它就不纠偏，只跟随目标。
    constexpr float kYawCmdDeadband = 0.15f;
    // IMU yaw 与底盘 vw 的符号一致性。若 VOFA+ 里确认方向相反，改 -1.0f。
    constexpr float kYawSign = 1.0f;

    // --------------------------------------------- 松手后的"保持"行为（C5）
    // 位置保持：松杆（三轴指令恰好为 0）+ S 档时，按里程计把车拉回参考位置。
    //
    // 关键改动：参考点取 **停稳之后** 的位置，而不是"松手那一瞬间"的位置。
    // 松手后车还会滑一点，如果拿松手点当参考，它就会一路往回挪（之前的现象）。
    // 现在先等 kPosHoldSettleMs，停稳了才把当前位置记为参考点。
    //
    // 里程计来自轮速解算，轮子打滑会漂，所以修正参数都取保守值。
    // 需要临时关掉：poshold off
    constexpr bool  kPosHoldDefaultOn = true;
    constexpr std::uint32_t kPosHoldSettleMs = 250;  // 松手后等这么久再锁参考点
    constexpr float kPosHoldKpXY      = 1.6f;   // 位移误差(m) -> 回位速度(m/s)
    constexpr float kPosHoldMaxMps    = 0.20f;  // 回位速度上限（慢一点，别像被拽）
    constexpr float kPosHoldDeadMps   = 0.005f; // 输出死区（只用来压噪声）
    // 位移门槛带回差：超过 2 cm 开始回位，回到 0.8 cm 以内停手。
    // 单阈值会在边界上反复启停（看起来像轻微抖动），回差能避免。
    constexpr float kPosHoldEngageM   = 0.020f; // 开始回位
    constexpr float kPosHoldStopM     = 0.008f; // 回位结束
    constexpr float kPosHoldGiveUpM   = 1.5f;   // 偏离超过它放弃回位并重新锁定

    // 速度环积分清理：目标为 0 时每周期清积分。
    // 不做这件事，松手/停止时残余积分会继续给电流，先冲过头再反向补回来，
    // 表现为停不稳、甚至反着蹭一下。清掉之后只用 P 项刹车，停得更干脆。
    constexpr bool  kResetIntegralOnZeroTarget = true;


    // ------------------------------------------------------------------- loops
    // Velocity loop: rad/s error -> amps. The driver library default (0.5 / 0)
    // saturates at a couple of amps and stalls in gearbox friction; 1.2 / 0.15
    // is the value that was measured to track 2 rad/s on the bench wheel.
    //
    // 整车负载下 1.2 推起来偏软（"没力气"），提到 1.6 / 0.20。
    // 在线可调，不用重烧：speed_pid 0 <kp> <ki> <kd>（0 = 四轮一起）
    constexpr float kSpeedKp = 1.60f;
    constexpr float kSpeedKi = 0.20f;
    constexpr float kSpeedKd = 0.00f;
    constexpr float kSpeedMaxOutputA = 10.0f;    // output current ceiling
    constexpr float kSpeedIntegralLimit = 5.0f;  // anti-windup clamp
    constexpr float kSpeedDeadband = 0.0f;

    // 目标速度死区：低于这个值的轮速目标直接当成 0。
    // 原因：M3508 + 19:1 在输出轴约 0.6~0.8 rad/s 以下起转不了，
    // 若给一个 0.03 rad/s 的小目标，速度环会一直积分到 0.6~0.8 A 的持续电流，
    // 表现为"静止时轮子偶尔蠕动一下、电机持续发热"。取 0.10 远低于起转门槛。
    constexpr float kSpeedTargetDeadband = 0.10f;

    // Current loop: amp error -> amp trim, closed on the C620 ammeter.
    constexpr float kCurrentKp = 0.5f;
    constexpr float kCurrentKi = 0.0f;
    constexpr float kCurrentKd = 0.0f;
    constexpr float kCurrentMaxOutput = 10.0f;
    constexpr float kCurrentIntegralLimit = 5.0f;

    // ------------------------------------------------------------- task timing
    // 控制/发送周期（SC0）：必须等于 C620 的反馈周期，规定 500 Hz = 2 ms。
    //
    // 上下界都由硬件与算法决定，别随手改：
    //   * 比反馈慢太多 → trackAngle() 的半圈展开会丢圈。满速转子约 9250 rpm 时，
    //     2 ms 转 0.31 圈（安全），5 ms 就转 0.77 圈（会丢圈）；
    //   * 比反馈快 → 同一个反馈样本被用两次但 dt 仍按控制周期给，积分按控制频率
    //     累积、反馈却只更新一半频率，等效 Ki 翻倍（速度环会超调/振荡）。
    constexpr std::uint32_t kPeriodTicks = 2; // FreeRTOS tick = 1 ms
    constexpr std::uint32_t kPeriodMs    = kPeriodTicks;
    constexpr float         kPeriodS     = static_cast<float>(kPeriodMs) * 0.001f;
    constexpr float         kControlHz   = 1000.0f / static_cast<float>(kPeriodMs);

    // Measurements above this are treated as a stall (logging blocked the loop)
    // and the nominal period is used instead. 标称 2 ms，20 ms 是 10 倍余量。
    constexpr float kMaxDtS = 0.020f;

    // One console line per second while a shell request is active.
    constexpr std::uint32_t kLogIntervalMs = 1000;

    // ------------------------------------------------------- debug: bus locator
    // Sends a zero 0x200 frame on FDCAN1/2/3 without driving any motor, so the
    // bus that owns a live ESC stays out of bus-off. For bring-up only.
    constexpr bool kBusProbe = false;
    constexpr std::uint32_t kProbePeriodMs = 10;
}
