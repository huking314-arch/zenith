
#include "chassis_task.hpp"
#include "chassis_cmd.hpp"
#include "MecanumSolver.hpp"
#include "YawCompensator.hpp"
#include "island.hpp"
#include "referee_ui.hpp"
#include "chassis_def.hpp"
#include "cmd_queue.hpp"
#include "cmsis_os2.h"
#include "dji_m3508.hpp"
#include "fdcan.h"
#include "logging.h"
#include "state.hpp"
#include <array>
#include <cmath>
#include <cstdio>

namespace

{
    
    constexpr std::uint32_t kPeriodMs = chassis_def::kPeriodMs;
    constexpr float kPeriodS = chassis_def::kPeriodS;
    constexpr one::pid::PidParams<float> kDefaultVelPid{

        .Kp = chassis_def::kSpeedKp,
        .Ki = chassis_def::kSpeedKi,
        .Kd = chassis_def::kSpeedKd,
        .MaxOutput = chassis_def::kSpeedMaxOutputA,
        .Deadband = chassis_def::kSpeedDeadband,
        .IntegralLimit = chassis_def::kSpeedIntegralLimit,
    };
    constexpr float kMaxDtS = chassis_def::kMaxDtS;
    constexpr std::uint32_t kLogIntervalMs = chassis_def::kLogIntervalMs;
    constexpr bool kBusProbe = chassis_def::kBusProbe;
    constexpr std::uint32_t kProbePeriodMs = chassis_def::kProbePeriodMs;

    float measureDt()
    {
        static std::uint32_t last = DWT->CYCCNT;
        static bool primed = false;
        const std::uint32_t now = DWT->CYCCNT;

        if (!primed)
        {
            primed = true;
            last = now;
            return kPeriodS;
        }
        const std::uint32_t delta = now - last;
        last = now;
        const float dt = static_cast<float>(delta) / (static_cast<float>(SystemCoreClock) * 1.0e-6f);

        if (dt <= 0.0f || dt > kMaxDtS)
            return kPeriodS;
        return dt;
    }

    [[nodiscard]] inline float speedWithDeadband(float target)
    {
        return (target > -chassis_def::kSpeedTargetDeadband &&
                target < chassis_def::kSpeedTargetDeadband)
                   ? 0.0f
                   : target;
    }

    using WheelSpeeds = std::array<float, 4>;
    using Corner = algo::WheelIndex;

    constexpr Corner kCornerOfWheel[4] = {
        algo::kFrontRight,
        algo::kFrontLeft,
        algo::kRearLeft,
        algo::kRearRight,
    };

    algo::MecanumGeometry makeGeometry()
    {

        algo::MecanumGeometry geom{};
        geom.wheel_radius_m = chassis_def::kWheelRadiusM;
        geom.half_wheelbase_m = chassis_def::kHalfWheelbaseM;
        geom.half_track_m = chassis_def::kHalfTrackM;
        geom.max_wheel_rad_s = chassis_def::kMaxWheelRadS;
        for (unsigned esc = 0; esc < 4; ++esc)
            geom.wheel_sign[kCornerOfWheel[esc]] = chassis_def::kWheelDirection[esc];
        return geom;
    }

    WheelSpeeds cornerToWheel(const std::array<float, algo::kWheelCount>& corner)
    {

        WheelSpeeds out{};
        for (unsigned esc = 0; esc < 4; ++esc)
            out[esc] = corner[kCornerOfWheel[esc]];
        return out;
    }

    enum FaultBit : std::uint8_t
    {

        kFaultWheelLost = 1U << 0,

        kFaultMotorError = 1U << 1,

        kFaultOverTemp = 1U << 2,

        kFaultBusOff = 1U << 3,

        kFaultRemoteLost = 1U << 4,
    };

    struct FaultMonitor
    {
        std::uint8_t flags = 0;
        std::uint8_t wheels = 0;
        bool active = false;
        std::uint32_t healthy_since = 0;
        std::uint32_t healthy_ms = 0;
        std::uint32_t last_alarm_ms = 0;
        bool led_on = false;
        std::uint32_t last_led_ms = 0;
    };

    struct AlarmPattern
    {
        std::uint16_t tone;
        std::uint16_t times;
        std::uint16_t duration;
    };

    AlarmPattern alarmFor(const std::uint8_t flags, const std::uint8_t wheel_mask)
    {
        if (flags & kFaultWheelLost)
        {
            std::uint16_t beeps = 1;
            for (unsigned i = 0; i < 4; ++i)
                if (wheel_mask & (1u << i))
                {
                    beeps = static_cast<std::uint16_t>(i + 1);
                    break;
                }
            return {3, beeps, 130};
        }
        if (flags & kFaultBusOff)
            return {5, 5, 80};
        if (flags & kFaultMotorError)
            return {6, 3, 120};
        if (flags & kFaultOverTemp)
            return {7, 1, 400};
        return {4, 2, 150};
    }

    struct MelodyNote
    {
        std::uint8_t tone;
        std::uint16_t duration;
        std::uint16_t gap;
    };

    constexpr MelodyNote kTwinkle[] = {
        {1, 170, 40}, {1, 170, 40}, {5, 170, 40}, {5, 170, 40}, {6, 170, 40},
        {6, 170, 40}, {5, 340, 90}, {4, 170, 40}, {4, 170, 40}, {3, 170, 40},
        {3, 170, 40}, {2, 170, 40}, {2, 170, 40}, {1, 380, 0},
    };
    constexpr std::size_t kTwinkleCount = sizeof(kTwinkle) / sizeof(kTwinkle[0]);

    void logFaultEdge(const char* tag, const FaultMonitor& monitor,
                      motor::DjiM3508Motor (&wheels)[4])
    {
        char detail[96];
        detail[0] = '\0';
        std::size_t used = 0;

        for (unsigned i = 0; i < 4; ++i)
        {

            if ((monitor.wheels & (1U << i)) == 0)
                continue;
            const auto err = wheels[i].extendedFeedback().error;
            const int written = std::snprintf(

                detail + used, sizeof(detail) - used, " ESC%u(err=%u,temp=%uC,online=%d)",
                i + 1, static_cast<unsigned>(err),
                static_cast<unsigned>(wheels[i].extendedFeedback().temperature_c),
                wheels[i].isOnline(chassis_def::kOfflineTimeoutMs) ? 1 : 0);
            if (written <= 0)
                break;

            used += static_cast<std::size_t>(written);

            if (used >= sizeof(detail))
                break;
        }
        log_wrn("[chassis] %s flags=0x%02X%s", tag, static_cast<unsigned>(monitor.flags), detail);
    }
}

extern "C" void StartChassisTask(void*)
{

    using motor::DjiM3508Motor;
    static DjiM3508Motor wheels[]{

        DjiM3508Motor(&hfdcan2, {.esc_id = 1, .vel_pid = kDefaultVelPid}),

        DjiM3508Motor(&hfdcan2, {.esc_id = 2, .vel_pid = kDefaultVelPid}),

        DjiM3508Motor(&hfdcan2, {.esc_id = 3, .vel_pid = kDefaultVelPid}),

        DjiM3508Motor(&hfdcan2, {.esc_id = 4, .vel_pid = kDefaultVelPid}),
    };

    static algo::MecanumSolver solver{makeGeometry()};

    static algo::YawCompensator yaw_comp{};

    static bool yaw_enabled = chassis_def::kYawCompDefaultOn;

    static algo::YawGains yaw_gains{

        .kp = chassis_def::kYawKp,

        .kd = chassis_def::kYawKd,

        .max_comp_rad_s = chassis_def::kYawMaxComp,

        .cmd_deadband_rad_s = chassis_def::kYawCmdDeadband,
    };

    yaw_comp.setGains(yaw_gains);

    static float yaw_target_dbg = 0.0f;

    static float yaw_current_dbg = 0.0f;

    static float yaw_error_dbg = 0.0f;

    static float yaw_comp_dbg = 0.0f;

    static bool yaw_holding_dbg = false;

    const auto applyYaw = [](algo::ChassisTwist twist, const float dt) {
        const auto imu = state::get<ImuState>();
        const float yaw_now = algo::wrapToPi(imu.euler_angle.yaw * chassis_def::kYawSign);

        yaw_current_dbg = yaw_now;

        if (!yaw_enabled)
        {

            yaw_target_dbg = yaw_now;

            yaw_error_dbg = 0.0f;

            yaw_comp_dbg = 0.0f;

            yaw_holding_dbg = false;
            return twist;
        }

        const float gyro_z = imu.gyro.z * chassis_def::kYawSign;
        const float vw_out = yaw_comp.update(twist.vw_rad_s, yaw_now, gyro_z, dt);

        yaw_target_dbg = yaw_comp.targetRad();

        yaw_error_dbg = algo::wrapToPi(yaw_target_dbg - yaw_now);

        yaw_comp_dbg = vw_out - twist.vw_rad_s;

        yaw_holding_dbg = yaw_comp.holding() &&

                          std::fabs(twist.vw_rad_s) <= yaw_gains.cmd_deadband_rad_s;
        twist.vw_rad_s = vw_out;
        return twist;
    };

    if (!motor::MotorBase::initBus(&hfdcan2))
    {

        log_err("Chassis: FDCAN2 init failed");

        osThreadExit();
    }

    if constexpr (kBusProbe)
    {
        static DjiM3508Motor probe_can1(&hfdcan1, {.esc_id = 6});
        static DjiM3508Motor probe_can3(&hfdcan3, {.esc_id = 5});
        if (!motor::MotorBase::initBus(&hfdcan1))
            log_wrn("[probe] FDCAN1 start failed");
        if (!motor::MotorBase::initBus(&hfdcan3))
            log_wrn("[probe] FDCAN3 start failed");
        log_wrn("[probe] BUS PROBE: sending 0x200 on FDCAN1/2/3 every %u ms",
                static_cast<unsigned>(kProbePeriodMs));
    }
    else
    {
        log_inf("[chassis] idle: all wheels disabled, waiting for shell commands "
                "(motor / motor_vel / bmotor / bmotor_vel)");
    }

    std::uint32_t next_log_ms = 0;
    std::uint32_t next_probe_ms = 0;
    bool estop_logged = false;
    bool safe_logged = false;

    // 位置保持（仅 S 档 + 松杆）：用编码器积分出位移，推走后自动回位
    // 拨轮分区（0=最小 1=中间 2=最大）+ 扳机/按键上升沿
    // 子模式：0=CHASSIS 1=SPIN 2=KEYBOARD 3=GIMBAL（仅 S 档内有效）
    // 键鼠模式：档位锁存（0=正常 1=快 2=慢）+ 刹车窗口
    int kb_gear = 0;
    bool kb_prev_shift = false;
    bool kb_prev_ctrl = false;
    std::uint32_t kb_brake_until = 0;
    int sub_mode = 0;
    int dial_zone = 1;
    bool prev_trigger = false;
    bool prev_rbtn = false;
    bool prev_lbtn = false;
    bool wheel_hold_init = false;                  // 单轮角度保持是否已记录目标
    float wheel_hold_angle[4] = {0.0f, 0.0f, 0.0f, 0.0f};
    bool pos_hold_active = false;
    float pos_hold_x = 0.0f;      // 目标位移
    float pos_hold_y = 0.0f;
    float odo_x = 0.0f;           // 里程计累计位移
    float odo_y = 0.0f;
    bool remote_was_online = false;

    std::uint32_t remote_lost_led_until = 0;

    std::size_t melody_index = 0;
    std::uint32_t melody_next_ms = 0;

    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

    const auto frame_sync = [] {
        osDelay(kPeriodMs);
    };

    // 登岛机构：CAN3 上的 4 个电机（前部履带 + 后部腿关节）
    if (!island::init())
        log_err("[chassis] island module init failed (CAN3)");

    for (;;)
    {
        const float dt_s = measureDt();

        ChassisState snapshot{};
        for (std::size_t i = 0; i < std::size(wheels); ++i)
        {
            auto& wheel = wheels[i];
            const auto fb = wheel.feedback();
            snapshot.speed_rad_s[i] = fb.speed_rad_s;

            snapshot.current_a[i] = fb.current_a;

            snapshot.position_rad[i] = fb.position_rad;

            snapshot.temperature_c[i] = wheel.extendedFeedback().temperature_c;

            snapshot.error_code[i] = static_cast<uint8_t>(wheel.extendedFeedback().error);

            if (wheel.isOnline())

                snapshot.online_mask |= 1U << i;
        }

        const std::uint32_t now_ms = osKernelGetTickCount();

        chassis_cmd::Gains gains{};

        if (chassis_cmd::takeGains(gains))
        {

            for (std::size_t i = 0; i < std::size(wheels); ++i)
            {

                if (gains.wheel != chassis_cmd::kAllWheels && gains.wheel != i)
                    continue;

                switch (gains.loop)
                {

                case chassis_cmd::Loop::current:

                    wheels[i].setCurrentGains(gains.kp, gains.ki, gains.kd);
                    break;
                default:

                    wheels[i].setVelocityGains(gains.kp, gains.ki, gains.kd);
                    break;
                }
            }
            const char* loop_name = gains.loop == chassis_cmd::Loop::current ? "current"

                                                                               : "speed";

            log_inf("[chassis] %s gains applied to %s: Kp=%.2f Ki=%.3f Kd=%.3f",
                    loop_name,
                    gains.wheel == chassis_cmd::kAllWheels ? "all ESCs" : "one ESC",

                    static_cast<double>(gains.kp), static_cast<double>(gains.ki),

                    static_cast<double>(gains.kd));
        }

        std::uint8_t loop_mode = 0;

        if (chassis_cmd::takeLoopMode(loop_mode))
        {
            const motor::LoopMode mode = loop_mode == 2 ? motor::LoopMode::speed_current

                                                        : motor::LoopMode::speed_only;

            for (auto& wheel : wheels)

                wheel.setLoopMode(mode);

            log_inf("[chassis] loop mode -> %s",

                    loop_mode == 2 ? "speed -> current" : "speed only");
        }

        chassis_cmd::Limits limits{};

        if (chassis_cmd::takeLimits(limits))
        {

            for (std::size_t i = 0; i < std::size(wheels); ++i)
            {

                if (limits.wheel == chassis_cmd::kAllWheels || limits.wheel == i)

                    wheels[i].setVelocityLimits(limits.integral_limit, limits.max_output);
            }

            log_inf("[chassis] velocity limits applied: integral=%.2f max_output=%.2f A",

                    static_cast<double>(limits.integral_limit),

                    static_cast<double>(limits.max_output));
        }

        chassis_cmd::YawTuning yaw_cfg{};

        if (chassis_cmd::takeYaw(yaw_cfg))
        {

            yaw_enabled = yaw_cfg.enable;
            yaw_gains.kp = yaw_cfg.kp;
            yaw_gains.kd = yaw_cfg.kd;
            yaw_gains.max_comp_rad_s = yaw_cfg.max_comp_rad_s;
            yaw_gains.cmd_deadband_rad_s = yaw_cfg.cmd_deadband_rad_s;
            yaw_comp.setGains(yaw_gains);
            yaw_comp.reset();
            log_inf("[chassis] yaw comp %s: Kp=%.2f Kd=%.3f max=%.2f deadband=%.2f rad/s",
                    yaw_enabled ? "ON" : "OFF", static_cast<double>(yaw_gains.kp),
                    static_cast<double>(yaw_gains.kd),
                    static_cast<double>(yaw_gains.max_comp_rad_s),
                    static_cast<double>(yaw_gains.cmd_deadband_rad_s));
        }

        if (chassis_cmd::isEmergencyStopped())
        {
            for (auto& wheel : wheels)
                wheel.disable();
            if (!estop_logged)
            {
                estop_logged = true;
                log_wrn("[chassis] EMERGENCY STOP latched, all wheels disabled "
                        "(send 'resume' to clear)");
            }
            snapshot.timestamp_ms = HAL_GetTick();
            state::write(snapshot);
            DjiM3508Motor::flushBus(&hfdcan2);
            frame_sync();
            continue;
        }
        estop_logged = false;

        {
            static FaultMonitor monitor;
            static std::uint32_t next_bus_diag_ms = 0;
            static bool ever_seen[4]{};
            static bool was_online[4]{};   // 上一周期的在线状态，用于立即打印掉线/恢复

            std::uint8_t flags = 0;
            std::uint8_t wheel_mask = 0;

            for (std::size_t i = 0; i < std::size(wheels); ++i)
            {
                auto& wheel = wheels[i];
                const bool online = wheel.isOnline(chassis_def::kOfflineTimeoutMs);

                // 掉线/恢复立即打印（不等 FAULT_SAFE 的 1 秒节流），
                // 这样操作者在 WindShell 里能马上看到是哪个 ESC 掉了。
                if (online != was_online[i])
                {
                    was_online[i] = online;
                    if (online)
                        log_inf("[chassis] ESC%u back online", i + 1);
                    else
                        log_wrn("[chassis] ESC%u OFFLINE (>%u ms no feedback)", i + 1,
                                static_cast<unsigned>(chassis_def::kOfflineTimeoutMs));
                }

                if (online && !ever_seen[i])
                {
                    ever_seen[i] = true;
                    log_inf("[chassis] ESC%u online, drop-out monitoring armed", i + 1);
                }

                if (!online)
                {
                    if (chassis_def::kOnlyMonitorSeenWheels && !ever_seen[i])
                        continue;
                    flags |= kFaultWheelLost;
                    wheel_mask |= static_cast<std::uint8_t>(1U << i);
                    continue;
                }

                const auto ext = wheel.extendedFeedback();
                if (ext.error != motor::C620Error::Ok)
                {
                    flags |= kFaultMotorError;
                    wheel_mask |= static_cast<std::uint8_t>(1U << i);
                }
                if (static_cast<float>(ext.temperature_c) > chassis_def::kMaxTemperatureC)
                {
                    flags |= kFaultOverTemp;
                    wheel_mask |= static_cast<std::uint8_t>(1U << i);
                }
            }

            if (static_cast<std::int32_t>(now_ms - next_bus_diag_ms) >= 0)
            {
                const auto diag = motor::MotorBase::snapshotCanBusDiag(&hfdcan2);
                if (diag.bus_off > 0 || diag.tx_error_cnt > 96 || diag.rx_error_cnt > 96)
                    flags |= kFaultBusOff;

                static std::uint32_t bus_off_since_ms = 0;
                static std::uint32_t last_restart_ms = 0;
                if (diag.bus_off > 0)
                {
                    if (bus_off_since_ms == 0)
                        bus_off_since_ms = now_ms;
                    const bool over =
                        (now_ms - bus_off_since_ms) >= chassis_def::kBusOffRestartMs;
                    const bool cooled =
                        last_restart_ms == 0 ||
                        (now_ms - last_restart_ms) >= chassis_def::kBusOffRestartCooldownMs;
                    if (over && cooled)
                    {
                        log_wrn("[chassis] FDCAN2 bus-off for %u ms, restarting controller",
                                static_cast<unsigned>(now_ms - bus_off_since_ms));
                        HAL_FDCAN_Stop(&hfdcan2);
                        HAL_FDCAN_Start(&hfdcan2);
                        last_restart_ms = now_ms;
                        bus_off_since_ms = 0;
                    }
                }
                else
                {
                    if (bus_off_since_ms != 0)
                        log_inf("[chassis] FDCAN2 bus-off cleared after %u ms",
                                static_cast<unsigned>(now_ms - bus_off_since_ms));
                    bus_off_since_ms = 0;
                }

                next_bus_diag_ms = now_ms + chassis_def::kBusDiagPeriodMs;
            }

            if constexpr (chassis_def::kFaultOnRemoteLoss)
            {
                if (!state::get<RemoteState>().online)
                    flags |= kFaultRemoteLost;
            }

            static std::uint32_t task_start_ms = 0;
            static bool grace_logged = false;
            if (task_start_ms == 0)
                task_start_ms = now_ms;
            if ((now_ms - task_start_ms) < chassis_def::kFaultGraceMs)
            {
                flags = 0;
                wheel_mask = 0;
            }
            else if (!grace_logged)
            {
                grace_logged = true;
                log_inf("[chassis] fault monitoring armed after %u ms grace",
                        static_cast<unsigned>(chassis_def::kFaultGraceMs));
            }

            monitor.flags = flags;
            if (flags != 0)
                monitor.wheels = wheel_mask;

            if (flags != 0)
            {
                const bool was_active = monitor.active;
                monitor.active = true;
                monitor.healthy_since = 0;
                monitor.healthy_ms = 0;

                for (auto& wheel : wheels)
                    wheel.disable();
                for (std::size_t i = 0; i < std::size(wheels); ++i)
                    snapshot.target_speed_rad_s[i] = 0.0f;

                yaw_comp.reset();

                if (was_active == false ||
                    (now_ms - monitor.last_alarm_ms) >= chassis_def::kAlarmPeriodMs)
                {
                    const AlarmPattern pattern = alarmFor(flags, monitor.wheels);
                    const auto status = cmd::push(BuzzerCmd{
                        .tone = pattern.tone, .times = pattern.times,
                        .duration = pattern.duration});
                    if (status == osOK)
                        monitor.last_alarm_ms = now_ms;

                    char detail[128];
                    char* out = detail;
                    const char* end = detail + sizeof(detail);
                    auto append = [&](const char* fmt, auto... args) {
                        const int n = std::snprintf(out, static_cast<std::size_t>(end - out),
                                                    fmt, args...);
                        if (n > 0 && out + n < end)
                            out += n;
                    };
                    out += 0;
                    detail[0] = '\0';
                    append("FAULT:");
                    for (unsigned i = 0; i < 4; ++i)
                        if (monitor.wheels & (1u << i))
                            append(" ESC%u", i + 1);
                    if (flags & kFaultMotorError)
                        append(" motor-error");
                    if (flags & kFaultOverTemp)
                        append(" over-temp");
                    if (flags & kFaultBusOff)
                        append(" bus-off");
                    if (flags & kFaultRemoteLost)
                        append(" remote-lost");
                    append(" (motors disabled)");
                    log_wrn("[chassis] %s", detail);
                }

                if (!was_active)
                {
                    monitor.led_on = true;
                    monitor.last_led_ms = now_ms;
                    state::write(LedState{true, 255, 0, 0});
                    logFaultEdge("FAULT_SAFE entered", monitor, wheels);
                }
                else if ((now_ms - monitor.last_led_ms) >= chassis_def::kFaultLedBlinkMs)
                {
                    monitor.last_led_ms = now_ms;
                    monitor.led_on = !monitor.led_on;
                    state::write(LedState{true, static_cast<std::uint8_t>(monitor.led_on ? 255 : 0),
                                          0, 0});
                }

                snapshot.fault_flags = flags;
                snapshot.fault_wheels = wheel_mask;
                snapshot.fault_active = true;
                snapshot.fault_healthy_ms = 0;
                snapshot.timestamp_ms = now_ms;
                state::write(snapshot);
                DjiM3508Motor::flushBus(&hfdcan2);
                frame_sync();
                continue;
            }

            if (monitor.active)
            {
                if (monitor.healthy_since == 0)
                    monitor.healthy_since = now_ms;
                monitor.healthy_ms = now_ms - monitor.healthy_since;

                if (monitor.healthy_ms >= chassis_def::kRecoverStableMs)
                {
                    monitor.active = false;
                    monitor.healthy_since = 0;
                    monitor.wheels = 0;
                    log_wrn("[chassis] FAULT_SAFE cleared after %u ms healthy; commands start from zero",
                            static_cast<unsigned>(monitor.healthy_ms));
                    state::write(LedState{false, 0, 0, 0});
                    for (std::size_t i = 0; i < std::size(wheels); ++i)
                        snapshot.target_speed_rad_s[i] = 0.0f;
                }
                else
                {
                    for (auto& wheel : wheels)
                        wheel.disable();
                    snapshot.fault_flags = 0;
                    snapshot.fault_wheels = monitor.wheels;
                    snapshot.fault_active = true;
                    snapshot.fault_healthy_ms = monitor.healthy_ms;
                    snapshot.timestamp_ms = now_ms;
                    state::write(snapshot);
                    DjiM3508Motor::flushBus(&hfdcan2);
                    frame_sync();
                    continue;
                }
            }

            snapshot.fault_flags = 0;
            snapshot.fault_wheels = 0;
            snapshot.fault_active = false;
            snapshot.fault_healthy_ms = 0;
        }

        if constexpr (kBusProbe)
        {
            static const std::uint8_t zero_frame[8]{};
            if (static_cast<std::int32_t>(now_ms - next_probe_ms) >= 0)
            {
                motor::MotorBase::sendClassicFrame(&hfdcan1, 0x200u, zero_frame, 8);
                motor::MotorBase::sendClassicFrame(&hfdcan2, 0x200u, zero_frame, 8);
                motor::MotorBase::sendClassicFrame(&hfdcan3, 0x200u, zero_frame, 8);
                next_probe_ms = now_ms + kProbePeriodMs;
            }
            snapshot.timestamp_ms = HAL_GetTick();
            state::write(snapshot);
            frame_sync();
            continue;
        }

        const chassis_cmd::Request request = chassis_cmd::poll();

        // 登岛测试：ESC1 相对定位。默认 180° / 0.25 s，位置环串速度环。
        // 转到位或超时即停；其他命令仍可通过 chassis_cmd 覆盖本请求。
        if (request.mode == chassis_cmd::Mode::wall_flip && request.drives(0))
        {
            constexpr float kOnWallTimeS = 0.25f;   // 180° 的名义耗时
            constexpr float kPosDeadband = 0.006f;  // rad, 约 0.34°（太小会抖，太大累积偏差）
            constexpr std::uint32_t kTimeoutMs = 3000;

            static std::uint32_t flip_seen = 0;
            static float flip_target = 0.0f;
            static float flip_base = 0.0f;      // 上一次的目标位置，误差不往下一次累积
            static bool flip_base_valid = false;
            static float flip_delta = 0.0f;
            static std::uint32_t flip_start_ms = 0;

            if (flip_seen != request.expire_ms)
            {
                flip_seen = request.expire_ms;
                flip_delta = request.value;
                // 首次以实测位置为基准；之后以"上一次目标"为基准，
                // 这样每次的剩余定位误差不会被带进下一次（不会越跑越偏）。
                if (!flip_base_valid)
                {
                    flip_base = snapshot.position_rad[0];
                    flip_base_valid = true;
                }
                flip_target = flip_base + flip_delta;
                flip_base = flip_target;
                flip_start_ms = now_ms;
                log_inf("[onwall] start: delta=%.3f rad -> target %.3f rad",
                        static_cast<double>(flip_delta), static_cast<double>(flip_target));
            }

            const float pos = snapshot.position_rad[0];
            float err = flip_target - pos;
            const float abs_err = (err < 0.0f) ? -err : err;
            const float abs_delta = (flip_delta < 0.0f) ? -flip_delta : flip_delta;
            float max_rate = abs_delta / kOnWallTimeS * 1.5f;
            if (max_rate > chassis_def::kMaxWheelRadS)
                max_rate = chassis_def::kMaxWheelRadS;

            if (abs_err < kPosDeadband || (now_ms - flip_start_ms) > kTimeoutMs)
            {
                wheels[0].disable();
                snapshot.target_speed_rad_s[0] = 0.0f;
                if (abs_err < kPosDeadband)
                    log_inf("[onwall] done: pos=%.3f rad (err %.3f)",
                            static_cast<double>(pos), static_cast<double>(err));
                else
                    log_wrn("[onwall] timeout at %.3f rad (err %.3f), gave up",
                            static_cast<double>(pos), static_cast<double>(err));
                chassis_cmd::release();
                state::write(snapshot);
                DjiM3508Motor::flushBus(&hfdcan2);
                frame_sync();
                continue;
            }

            float vel = err * 10.0f;
            if (vel > max_rate) vel = max_rate;
            if (vel < -max_rate) vel = -max_rate;

            // 最小爬行速度：M3508+19:1 在 0.6~0.8 rad/s 以下起转不了。
            // 误差变小后 P 输出会落到这个门槛以下 → 轮子卡住不动 →
            // 永远进不了死区，每次都停早 1° 左右，多次执行就累积偏差。
            constexpr float kCreepRadS = 1.2f;
            if (vel >= 0.0f && vel < kCreepRadS)
                vel = kCreepRadS;
            else if (vel < 0.0f && vel > -kCreepRadS)
                vel = -kCreepRadS;
            wheels[0].enable();
            wheels[0].setSpeedRadPerSec(vel);
            wheels[0].updateControl(dt_s);
            snapshot.target_speed_rad_s[0] = vel;
            for (std::size_t i = 1; i < std::size(wheels); ++i)
                wheels[i].disable();
            state::write(snapshot);
            DjiM3508Motor::flushBus(&hfdcan2);
            frame_sync();
            continue;
        }
        for (std::size_t i = 0; i < std::size(wheels); ++i)
            snapshot.target_speed_rad_s[i] = 0.0f;

        if (request.mode == chassis_cmd::Mode::speed_rad_s)
        {
            for (std::size_t i = 0; i < std::size(wheels); ++i)
            {
                if (request.drives(static_cast<std::uint8_t>(i)))
                    snapshot.target_speed_rad_s[i] = request.values[i];
            }
        }

        const auto remote = state::get<RemoteState>();

        // 航向补偿跟着档位走：S 档开启，N/C 关闭。
        // 之前只判定一次，若首个遥控帧来时档位不在 S（或还没对上频），
        // 就会永久锁成 OFF —— 这是"S 档补偿不好用"的直接原因。
        // 现在每个周期都比一次，只在状态变化时才下发，不会刷屏。
        if (remote.online)
        {
            const bool want_yaw = (remote.switch_state == chassis_def::kRemoteYawOnSwitch);
            auto tuning = chassis_cmd::yaw();
            if (tuning.enable != want_yaw)
            {
                tuning.enable = want_yaw;
                chassis_cmd::setYaw(tuning);
                log_inf("[yaw] switch=%u -> heading hold %s",
                        static_cast<unsigned>(remote.switch_state), want_yaw ? "ON" : "OFF");
            }
        }

        if (remote_was_online && !remote.online)
        {
            melody_index = 0;
            melody_next_ms = now_ms;
            state::write(LedState{true, 0, 200, 0});
            remote_lost_led_until = now_ms + 2000u;
            log_wrn("[chassis] remote lost: motors off (playing 小星星, green flash)");
        }
        remote_was_online = remote.online;


        // 遥控恢复也立即提示，方便确认对频是否成功
        if (!remote_was_online && remote.online)
            log_inf("[chassis] remote back online (switch=%u)",
                    static_cast<unsigned>(remote.switch_state));
        if (melody_index < kTwinkleCount)
        {
            if (static_cast<std::int32_t>(now_ms - melody_next_ms) >= 0)
            {
                const MelodyNote& note = kTwinkle[melody_index++];
                (void)cmd::push(BuzzerCmd{.tone = note.tone, .times = 1,
                                          .duration = note.duration});
                melody_next_ms = now_ms + note.duration + note.gap;
            }
        }

        if (remote_lost_led_until != 0 &&
            static_cast<std::int32_t>(now_ms - remote_lost_led_until) >= 0)
        {
            remote_lost_led_until = 0;
            state::write(LedState{false, 0, 0, 0});
        }
        // ---- 拨轮分区（带迟滞）+ 扳机/按键上升沿 ----
        // 拨轮是模拟量，边界必须带迟滞，否则会疯狂切换。
        // 扳机/按键是电平原，必须做上升沿，否则按住会重复触发。
        if (remote.online)
        {
            const float dial = remote.wheel;   // 已归一化到 [-1, 1]
            const int prev_zone = dial_zone;
            if (dial_zone == 2)
            {
                if (dial < 0.32f) dial_zone = (dial < -0.32f) ? 0 : 1;
            }
            else if (dial_zone == 0)
            {
                if (dial > -0.32f) dial_zone = (dial > 0.32f) ? 2 : 1;
            }
            else
            {
                // 拔轮满量程实测 0.49~0.53，所以进入阈值取 0.40（约 80% 行程），
                // 退出取 0.32，留 0.08 迟滞防抖。
                if (dial > 0.40f) dial_zone = 2;
                else if (dial < -0.40f) dial_zone = 0;
            }
            if (dial_zone != prev_zone)
                log_inf("[mode] dial zone %d -> %d (dial=%.2f)", prev_zone, dial_zone,
                        static_cast<double>(dial));

            const bool trig_edge = (remote.trigger != 0) && !prev_trigger;
            const bool rbtn_edge = (remote.custom_right != 0) && !prev_rbtn;
            const bool lbtn_edge = (remote.custom_left != 0) && !prev_lbtn;
            prev_trigger = (remote.trigger != 0);
            prev_rbtn = (remote.custom_right != 0);
            prev_lbtn = (remote.custom_left != 0);
            if (trig_edge)
                log_inf("[mode] trigger pressed (zone=%d)", dial_zone);
            if (rbtn_edge)
                log_inf("[mode] right button pressed");
            if (lbtn_edge)
                log_inf("[mode] left button pressed");

            // ---- 子模式切换 ----
            // 进入：拨轮分区 + 扳机确认（三模式统一，防误触）

            if (trig_edge)
            {
                int want = sub_mode;
                if (dial_zone == 1)
                    want = 1; // SPIN
                else if (dial_zone == 2)
                    want = 2; // KEYBOARD
                else
                    want = 3; // GIMBAL
                if (want != sub_mode)
                {
                    sub_mode = want;
                    log_inf("[mode] -> %s", (want == 1) ? "SPIN" : (want == 2) ? "KEYBOARD" : "GIMBAL");
                }
            }
            // 退出：右自定义键（三种模式统一）
            if (rbtn_edge && sub_mode != 0)
            {
                sub_mode = 0;
                log_inf("[mode] -> CHASSIS");
            }
        }

        // ---- KEYBOARD：WASD 平移 + 鼠标 X 转向 + Shift 加速 / Ctrl 慢速 ----
        // 注意：键鼠数据需要接收端 USB 连电脑并登录 RoboMaster Client 才会产生。
        if (sub_mode == 2)
        {
            constexpr std::int16_t kMouseDeadband = 30;   // 鼠标 X 死区，防漂移

            // Shift / Ctrl 是"按一下切换档位"，不需要一直按住。
            // 用上升沿检测，否则按住会每周期来回切。
            const bool shift_now = (remote.key_mask & (1u << 4)) != 0u;
            const bool ctrl_now = (remote.key_mask & (1u << 5)) != 0u;
            if (shift_now && !kb_prev_shift)
                kb_gear = (kb_gear == 1) ? 0 : 1;       // 快速档：按一下进，再按一下退
            if (ctrl_now && !kb_prev_ctrl)
                kb_gear = (kb_gear == 2) ? 0 : 2;       // 慢速档
            kb_prev_shift = shift_now;
            kb_prev_ctrl = ctrl_now;

            float scale = 1.0f;
            if (kb_gear == 1)
                scale = 1.5f;
            else if (kb_gear == 2)
                scale = 0.4f;

            float vx = 0.0f;
            float vy = 0.0f;
            if ((remote.key_mask & (1u << 0)) != 0u) vx += 1.0f;   // W
            if ((remote.key_mask & (1u << 1)) != 0u) vx -= 1.0f;   // S
            if ((remote.key_mask & (1u << 2)) != 0u) vy += 1.0f;   // A（左移为正）
            if ((remote.key_mask & (1u << 3)) != 0u) vy -= 1.0f;   // D

            float mouse_yaw = 0.0f;
            if (remote.mouse_x > kMouseDeadband)       mouse_yaw =  1.0f;
            else if (remote.mouse_x < -kMouseDeadband) mouse_yaw = -1.0f;

            algo::ChassisTwist twist{
                .vx_m_s = vx * chassis_def::kRemoteMaxLinearMps * scale,
                .vy_m_s = vy * chassis_def::kRemoteMaxLinearMps * scale,
                .vw_rad_s = -mouse_yaw * chassis_def::kKeyboardMaxYawRadS,
            };

            const WheelSpeeds kb_targets = cornerToWheel(solver.solve(twist));
            for (std::size_t i = 0; i < std::size(wheels); ++i)
            {
                if (kb_targets[i] > 0.05f || kb_targets[i] < -0.05f)
                {
                    kb_brake_until = now_ms + 200u;
                    break;
                }
            }
            for (std::size_t i = 0; i < std::size(wheels); ++i)
            {
                const float tgt = speedWithDeadband(kb_targets[i]);
                if (tgt == 0.0f)
                {
                    // 主动刹车：目标刚归零时不要立刻卸力，让速度环把轮子拉住，
                    // 否则车会靠惯性滑出去一段。200 ms 后再卸力。
                    if (static_cast<std::int32_t>(kb_brake_until - now_ms) > 0)
                    {
                        wheels[i].enable();
                        wheels[i].setSpeedRadPerSec(0.0f);
                        wheels[i].updateControl(dt_s);
                    }
                    else
                    {
                        wheels[i].disable();
                    }
                    snapshot.target_speed_rad_s[i] = 0.0f;
                }
                else
                {
                    wheels[i].enable();
                    wheels[i].setSpeedRadPerSec(tgt);
                    wheels[i].updateControl(dt_s);
                    snapshot.target_speed_rad_s[i] = tgt;
                }
            }
            snapshot.timestamp_ms = now_ms;
            state::write(snapshot);
            DjiM3508Motor::flushBus(&hfdcan2);
            frame_sync();
            continue;
        }

        // GIMBAL（云台）动作待实现，先锁死底盘保证安全。
        if (sub_mode == 3)
        {
            for (auto& wheel : wheels)
                wheel.disable();
            snapshot.timestamp_ms = now_ms;
            state::write(snapshot);
            DjiM3508Motor::flushBus(&hfdcan2);
            frame_sync();
            continue;
        }

        bool drive_all = false;
        WheelSpeeds wheel_targets{};

        if (remote.online)
        {
            // 只有 S 档允许底盘驱动；C（保护）和 N（机械臂）都锁死底盘。
            if (remote.switch_state != chassis_def::kChassisSwitch)
            {
                // 子模式只在 S 档内有效：离开 S 档一律回 CHASSIS。
                // 否则回到 S 档时会停在上次的模式（例如 KEYBOARD 锁死底盘），
                // 让人误以为车坏了。
                if (sub_mode != 0)
                {
                    sub_mode = 0;
                    log_inf("[mode] -> CHASSIS (left S gear)");
                }
                for (auto& wheel : wheels)
                    wheel.disable();
                snapshot.timestamp_ms = HAL_GetTick();
                state::write(snapshot);
                DjiM3508Motor::flushBus(&hfdcan2);
                if (!safe_logged)
                {
                    safe_logged = true;
                    log_wrn("[chassis] switch=%u: chassis locked (only S=%u drives)", static_cast<unsigned>(remote.switch_state), static_cast<unsigned>(chassis_def::kChassisSwitch));
                }
                frame_sync();
                continue;
            }

            safe_logged = false;
            algo::ChassisTwist twist{
                .vx_m_s = remote.ry * chassis_def::kRemoteMaxLinearMps,
                .vy_m_s = -remote.rx * chassis_def::kRemoteMaxLinearMps,
                .vw_rad_s = -remote.lx * chassis_def::kRemoteMaxYawRadS,
            };
            if (sub_mode == 1)   // SPIN：小陀螺模式（开环：场地系旋转 + 降额）
            {
                // 关掉位置保持（恒定旋转时位置必然变化）
                pos_hold_active = false;

                const auto imu_now = state::get<ImuState>();
                const float yaw_now = algo::wrapToPi(
                    imu_now.euler_angle.yaw * chassis_def::kYawSign);
                const float vx_field = twist.vx_m_s;
                const float vy_field = twist.vy_m_s;
                const float cc = std::cos(-yaw_now);
                const float ss = std::sin(-yaw_now);
                twist.vx_m_s = chassis_def::kSpinTranslateScale * (cc * vx_field - ss * vy_field);
                twist.vy_m_s = chassis_def::kSpinTranslateScale * (ss * vx_field + cc * vy_field);
                twist.vw_rad_s = chassis_def::kSpinRateRadS;
            }
            else
            {
                twist = applyYaw(twist, dt_s);
            }

            // ---- 里程计：把四轮实测转速转成车体速度并积分 ----
            {
                std::array<float, 4> corner_speed{};
                for (std::size_t i = 0; i < std::size(wheels); ++i)
                    corner_speed[kCornerOfWheel[i]] = snapshot.speed_rad_s[i];
                const auto odo_twist = solver.forward(corner_speed);
                odo_x += odo_twist.vx_m_s * dt_s;
                odo_y += odo_twist.vy_m_s * dt_s;
            }

            // ---- 位置保持：仅 S 档且三轴指令都在死区（松杆）时生效 ----
            const bool sticks_centred = (twist.vx_m_s == 0.0f) &&
                                        (twist.vy_m_s == 0.0f) &&
                                        (twist.vw_rad_s == 0.0f);
            if (sticks_centred && remote.switch_state == chassis_def::kRemoteYawOnSwitch)
            {
                if (!pos_hold_active)
                {
                    pos_hold_active = true;
                    pos_hold_x = odo_x;
                    pos_hold_y = odo_y;
                }
                const float ex = pos_hold_x - odo_x;
                const float ey = pos_hold_y - odo_y;
                const float dist = std::sqrt(ex * ex + ey * ey);
                if (dist > 1.5f)
                {
                    pos_hold_active = false;   // 推太远，放弃保持
                    log_wrn("[poshold] released: %.2f m away, gave up", static_cast<double>(dist));
                }
                else if (dist > 0.02f)
                {
                    constexpr float kKpXY = 2.0f;
                    constexpr float kMaxHoldMps = 0.30f;
                    constexpr float kHoldDeadMps = 0.05f;
                    float vx_corr = ex * kKpXY;
                    float vy_corr = ey * kKpXY;
                    if (vx_corr >  kMaxHoldMps) vx_corr =  kMaxHoldMps;
                    if (vx_corr < -kMaxHoldMps) vx_corr = -kMaxHoldMps;
                    if (vy_corr >  kMaxHoldMps) vy_corr =  kMaxHoldMps;
                    if (vy_corr < -kMaxHoldMps) vy_corr = -kMaxHoldMps;
                    // 输出死区：低于起转门槛只会堵转发热
                    if (vx_corr < kHoldDeadMps && vx_corr > -kHoldDeadMps) vx_corr = 0.0f;
                    if (vy_corr < kHoldDeadMps && vy_corr > -kHoldDeadMps) vy_corr = 0.0f;
                    twist.vx_m_s += vx_corr;
                    twist.vy_m_s += vy_corr;
                }
            }
            else
            {
                pos_hold_active = false;
            }
            wheel_targets = cornerToWheel(solver.solve(twist));
            drive_all = true;
        }
        else if (request.mode == chassis_cmd::Mode::twist)
        {
            algo::ChassisTwist twist{
                .vx_m_s = request.values[0],
                .vy_m_s = request.values[1],
                .vw_rad_s = request.values[2],
            };
            twist = applyYaw(twist, dt_s);
            wheel_targets = cornerToWheel(solver.solve(twist));
            drive_all = true;
        }
        else if (request.mode == chassis_cmd::Mode::speed_rad_s)
        {
            for (std::size_t i = 0; i < std::size(wheels); ++i)
            {
                if (request.drives(static_cast<std::uint8_t>(i)))
                    snapshot.target_speed_rad_s[i] = request.values[i];
            }
        }

        if (drive_all)
        {
            for (std::size_t i = 0; i < std::size(wheels); ++i)
                snapshot.target_speed_rad_s[i] = wheel_targets[i];
        }

        // ---- B 方案：单轮角度保持（不需要遥控，拨哪个轮子哪个就转回来）----
        // 注意：遥控在线时 drive_all 每周期都为 true（即使摇杆回中），
        // 所以不能只用 !drive_all 判断，还要看轮速目标是否为零。
        bool no_motion_cmd = true;
        if (drive_all)
        {
            for (std::size_t i = 0; i < std::size(wheels); ++i)
            {
                const float t_abs = (wheel_targets[i] < 0.0f) ? -wheel_targets[i]
                                                              : wheel_targets[i];
                if (t_abs > 0.05f)
                {
                    no_motion_cmd = false;
                    break;
                }
            }
        }
        if (no_motion_cmd && request.mode == chassis_cmd::Mode::off && chassis_cmd::wheelHold())
        {
            if (!wheel_hold_init)
            {
                for (std::size_t i = 0; i < std::size(wheels); ++i)
                    wheel_hold_angle[i] = snapshot.position_rad[i];
                wheel_hold_init = true;
                log_inf("[wheelhold] engaged, holding current angles");
            }

            constexpr float kHoldDeadbandRad = 0.02f;   // 约 1.1°
            constexpr float kCreepRadS = 3.0f;          // 高于 M3508 起转门槛，且能带起整车
            constexpr float kMaxHoldRadS = 12.0f;       // 回位速度上限（原来 3.0 太慢）

            for (std::size_t i = 0; i < std::size(wheels); ++i)
            {
                float err = wheel_hold_angle[i] - snapshot.position_rad[i];
                const float abs_err = (err < 0.0f) ? -err : err;
                if (abs_err > 6.2832f)   // 超过一圈：多半是被人拧远了，放弃该轮
                {
                    wheel_hold_angle[i] = snapshot.position_rad[i];
                    wheels[i].disable();
                    snapshot.target_speed_rad_s[i] = 0.0f;
                    continue;
                }
                if (abs_err < kHoldDeadbandRad)
                {
                    wheels[i].disable();
                    snapshot.target_speed_rad_s[i] = 0.0f;
                    continue;
                }
                // 位置环增益 20：误差 0.3 rad 就给满速，收敛更快
                float vel = err * 20.0f;
                if (vel > kMaxHoldRadS) vel = kMaxHoldRadS;
                if (vel < -kMaxHoldRadS) vel = -kMaxHoldRadS;
                if (vel >= 0.0f && vel < kCreepRadS) vel = kCreepRadS;
                else if (vel < 0.0f && vel > -kCreepRadS) vel = -kCreepRadS;
                wheels[i].enable();
                wheels[i].setSpeedRadPerSec(vel);
                wheels[i].updateControl(dt_s);
                snapshot.target_speed_rad_s[i] = vel;
            }
            state::write(snapshot);
            DjiM3508Motor::flushBus(&hfdcan2);
            frame_sync();
            continue;
        }
        else if (!chassis_cmd::wheelHold())
        {
            wheel_hold_init = false;   // 关闭时清掉记忆，下次开启重新记录
        }

        for (std::size_t i = 0; i < std::size(wheels); ++i)
        {
            auto& wheel = wheels[i];

            if (drive_all)
            {
                wheel.enable();
                wheel.setSpeedRadPerSec(speedWithDeadband(wheel_targets[i]));
                wheel.updateControl(dt_s);
                continue;
            }

            if (request.mode == chassis_cmd::Mode::off || !request.drives(static_cast<std::uint8_t>(i)))
            {
                wheel.disable();
                continue;
            }

            wheel.enable();
            const float target = request.values[i];
            switch (request.mode)
            {
            case chassis_cmd::Mode::current_a:
                wheel.setCurrentA(target);
                break;
            default:
                wheel.setSpeedRadPerSec(speedWithDeadband(target));
                wheel.updateControl(dt_s);
                break;
            }
        }

        if (request.mode != chassis_cmd::Mode::off &&
            static_cast<std::int32_t>(now_ms - next_log_ms) >= 0)
        {
            auto& driven = wheels[request.wheel];
            const auto fb = driven.feedback();
            const auto ext = driven.extendedFeedback();
            log_inf("[chassis] SHELL spd=%7.2f rad/s cur=%+6.2f A temp=%2uC err=%s%s",
                    static_cast<double>(fb.speed_rad_s),
                    static_cast<double>(fb.current_a),
                    static_cast<unsigned>(ext.temperature_c),
                    driven.statusStr(), driven.isOnline() ? "" : " (offline)");
            next_log_ms = now_ms + kLogIntervalMs;
        }

        snapshot.timestamp_ms = HAL_GetTick();
        state::write(snapshot);

        {
            ChassisCommandState cmd_state{};
            cmd_state.mode = static_cast<std::uint8_t>(request.mode);
            cmd_state.wheel = request.wheel;
            cmd_state.loop_mode = chassis_cmd::loopMode();
            cmd_state.estop = chassis_cmd::isEmergencyStopped();
            cmd_state.target = request.value;
            for (std::size_t i = 0; i < std::size(wheels); ++i)
            {
                cmd_state.speed_kp[i] = wheels[i].velocityKp();
                cmd_state.speed_ki[i] = wheels[i].velocityKi();
                cmd_state.speed_kd[i] = wheels[i].velocityKd();
                cmd_state.speed_integral_limit[i] = wheels[i].velocityIntegralLimit();
                cmd_state.speed_max_output[i] = wheels[i].velocityMaxOutput();
            }
            cmd_state.yaw_enabled = yaw_enabled;
            cmd_state.yaw_holding = yaw_holding_dbg;
            cmd_state.yaw_target = yaw_target_dbg;
            cmd_state.yaw_current = yaw_current_dbg;
            cmd_state.yaw_error = yaw_error_dbg;
            cmd_state.yaw_comp = yaw_comp_dbg;
            cmd_state.timestamp_ms = HAL_GetTick();
            state::write(cmd_state);
        }

        // 登岛机构：采样 + 速度/位置环 + CAN3 的 0x200 组帧
        // 自定义 UI 自检：10 Hz 画一个字符，验证 USART1 → 裁判系统 → 选手端链路
        {
            static std::uint32_t last_ui_ms = 0;
            if (now_ms - last_ui_ms >= 100u)
            {
                last_ui_ms = now_ms;
                referee_ui::selfTest();
            }
        }

        island::poll(dt_s);

        DjiM3508Motor::flushBus(&hfdcan2);

        frame_sync();
    }
}
