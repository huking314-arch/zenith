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
    constexpr float kRemoteMaxLinearMps = 1.0f;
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

    // 小陀螺模式：恒定自转角速度，以及平移降额（旋转+平移易让四轮饱和）
    constexpr float kSpinRateRadS = 3.0f;
    constexpr float kSpinTranslateScale = 0.6f;

    // ------------------------------------------------------- 故障监测与保护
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

    // ------------------------------------------------------------------- 总线恢复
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

    // ------------------------------------------------------------- 故障灯闪烁
    // 故障时红色与熄灭交替的周期（半周期）。
    constexpr uint32_t kFaultLedBlinkMs = 250;

    // ---------------------------------------------------------- Yaw 航向补偿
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

    // ------------------------------------------------------------------- loops
    // Velocity loop: rad/s error -> amps. The driver library default (0.5 / 0)
    // saturates at a couple of amps and stalls in gearbox friction; 1.2 / 0.15
    // is the value that was measured to track 2 rad/s on the bench wheel.
    constexpr float kSpeedKp = 1.20f;
    constexpr float kSpeedKi = 0.15f;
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
    // Control period in milliseconds. 1 kHz matches the C620 feedback rate.
    constexpr std::uint32_t kPeriodMs = 1;
    constexpr float kPeriodS = 0.001f;

    // Measurements above this are treated as a stall (logging blocked the loop)
    // and the nominal period is used instead.
    constexpr float kMaxDtS = 0.020f;

    // One console line per second while a shell request is active.
    constexpr std::uint32_t kLogIntervalMs = 1000;

    // ------------------------------------------------------- debug: bus locator
    // Sends a zero 0x200 frame on FDCAN1/2/3 without driving any motor, so the
    // bus that owns a live ESC stays out of bus-off. For bring-up only.
    constexpr bool kBusProbe = false;
    constexpr std::uint32_t kProbePeriodMs = 10;
}
