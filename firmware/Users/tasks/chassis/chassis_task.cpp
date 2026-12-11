// 底盘任务主循环（精简版）：初始化 → 故障监控 → 遥控/键鼠 → 电机输出。
// 状态机和故障逻辑已分别移入 chassis_remote.cpp / chassis_fault.cpp。

#include "chassis_task.hpp"
#include "chassis_cmd.hpp"
#include "chassis_def.hpp"
#include "chassis_fault.hpp"
#include "chassis_helpers.hpp"
#include "chassis_remote.hpp"
#include "cmd_queue.hpp"
#include "cmsis_os2.h"
#include "dji_m3508.hpp"
#include "fdcan.h"
#include "island.hpp"
#include "logging.h"
#include "state.hpp"
#include <array>
#include <cmath>
#include <cstdio>

extern "C" void StartChassisTask(void*)
{
    using motor::DjiM3508Motor;

    constexpr one::pid::PidParams<float> kDefaultVelPid{
        .Kp            = chassis_def::kSpeedKp,
        .Ki            = chassis_def::kSpeedKi,
        .Kd            = chassis_def::kSpeedKd,
        .MaxOutput     = chassis_def::kSpeedMaxOutputA,
        .Deadband      = chassis_def::kSpeedDeadband,
        .IntegralLimit = chassis_def::kSpeedIntegralLimit,
    };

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
        .kp               = chassis_def::kYawKp,
        .kd               = chassis_def::kYawKd,
        .max_comp_rad_s   = chassis_def::kYawMaxComp,
        .cmd_deadband_rad_s = chassis_def::kYawCmdDeadband,
    };
    yaw_comp.setGains(yaw_gains);

    static FaultMonitor fault_monitor{};
    static chassis_remote::State       remote_state{};

    // DWT 计时器（measureDt 依赖）
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0;
    DWT->CTRL  |= DWT_CTRL_CYCCNTENA_Msk;

    if (!motor::MotorBase::initBus(&hfdcan2))
    {
        log_err("[chassis] FDCAN2 init failed");
        osThreadExit();
    }

    if (!island::init())
        log_err("[chassis] island module init failed (CAN3)");

    log_inf("[chassis] idle: waiting for commands "
            "(motor / motor_vel / bmotor / bmotor_vel)");

    std::uint32_t next_log_ms = 0;
    bool estop_logged = false;

    // SC0：固定节拍。按绝对 tick 累加，避免 osDelay 的累积漂移；
    // 落后超过一拍时重新对齐，绝不追赶（追赶会连续产生短周期，把 dt 打乱）。
    std::uint32_t next_tick = osKernelGetTickCount() + chassis_def::kPeriodTicks;
    const auto frame_sync = [&next_tick]
    {
        next_tick += chassis_def::kPeriodTicks;
        if (static_cast<std::int32_t>(osKernelGetTickCount() - next_tick) > 0)
            next_tick = osKernelGetTickCount() + chassis_def::kPeriodTicks;
        osDelayUntil(next_tick);
    };

    // SC0：反馈频率观测（1 s 窗口）与控制周期实测，供 `chassis` 命令验收。
    std::uint32_t                rx_hz_window_ms = osKernelGetTickCount();
    std::array<std::uint32_t, 4> rx_count_prev{};
    std::array<std::uint16_t, 4> feedback_hz{};
    float dt_ms_avg = static_cast<float>(chassis_def::kPeriodMs);

    // =========================================================================
    for (;;)
    {
        const float         dt_s   = measureDt();
        const std::uint32_t now_ms = osKernelGetTickCount();

        // ---- 采样车轮状态 ---------------------------------------------------
        ChassisState snapshot{};
        for (std::size_t i = 0; i < std::size(wheels); ++i)
        {
            const auto fb  = wheels[i].feedback();
            const auto ext = wheels[i].extendedFeedback();
            snapshot.speed_rad_s[i]    = fb.speed_rad_s;
            snapshot.current_a[i]      = fb.current_a;
            snapshot.position_rad[i]   = fb.position_rad;
            snapshot.rx_count[i]       = fb.rx_count;
            snapshot.temperature_c[i]  = ext.temperature_c;
            snapshot.error_code[i]     = static_cast<uint8_t>(ext.error);
            if (wheels[i].isOnline())
                snapshot.online_mask |= 1U << i;
        }

        // SC0：1 s 窗口统计每轮实测反馈频率（验收判据，不阻塞、不占额外任务）
        const std::uint32_t rx_window_elapsed = now_ms - rx_hz_window_ms;
        if (rx_window_elapsed >= 1000U)
        {
            for (std::size_t i = 0; i < std::size(wheels); ++i)
            {
                const std::uint32_t rx = snapshot.rx_count[i];
                feedback_hz[i] = static_cast<std::uint16_t>(
                    (rx - rx_count_prev[i]) * 1000U / rx_window_elapsed);
                rx_count_prev[i] = rx;
            }
            rx_hz_window_ms = now_ms;
        }
        snapshot.feedback_hz = feedback_hz;

        // SC0：控制周期实测（一阶低通，α=0.05 ≈ 20 个周期的时间常数）
        dt_ms_avg        += 0.05f * (dt_s * 1000.0f - dt_ms_avg);
        snapshot.dt_ms    = dt_ms_avg;
        snapshot.loop_hz  = static_cast<std::uint16_t>(1000.0f / dt_ms_avg);

        // ---- Shell PID / limits / yaw 配置命令 -----------------------------
        chassis_cmd::Gains gains{};
        if (chassis_cmd::takeGains(gains))
        {
            for (std::size_t i = 0; i < std::size(wheels); ++i)
            {
                if (gains.wheel != chassis_cmd::kAllWheels && gains.wheel != i)
                    continue;
                if (gains.loop == chassis_cmd::Loop::current)
                    wheels[i].setCurrentGains(gains.kp, gains.ki, gains.kd);
                else
                    wheels[i].setVelocityGains(gains.kp, gains.ki, gains.kd);
            }
            const char* loop_name = (gains.loop == chassis_cmd::Loop::current)
                                        ? "current" : "speed";
            log_inf("[chassis] %s gains applied to %s: Kp=%.2f Ki=%.3f Kd=%.3f",
                    loop_name,
                    gains.wheel == chassis_cmd::kAllWheels ? "all ESCs" : "one ESC",
                    static_cast<double>(gains.kp),
                    static_cast<double>(gains.ki),
                    static_cast<double>(gains.kd));
        }

        std::uint8_t loop_mode_val = 0;
        if (chassis_cmd::takeLoopMode(loop_mode_val))
        {
            const motor::LoopMode mode = (loop_mode_val == 2)
                                             ? motor::LoopMode::speed_current
                                             : motor::LoopMode::speed_only;
            for (auto& wheel : wheels)
                wheel.setLoopMode(mode);
            log_inf("[chassis] loop mode -> %s",
                    loop_mode_val == 2 ? "speed -> current" : "speed only");
        }

        chassis_cmd::Limits limits{};
        if (chassis_cmd::takeLimits(limits))
        {
            for (std::size_t i = 0; i < std::size(wheels); ++i)
                if (limits.wheel == chassis_cmd::kAllWheels || limits.wheel == i)
                    wheels[i].setVelocityLimits(limits.integral_limit, limits.max_output);
            log_inf("[chassis] velocity limits: integral=%.2f max_output=%.2f A",
                    static_cast<double>(limits.integral_limit),
                    static_cast<double>(limits.max_output));
        }

        chassis_cmd::YawTuning yaw_cfg{};
        if (chassis_cmd::takeYaw(yaw_cfg))
        {
            yaw_enabled             = yaw_cfg.enable;
            yaw_gains.kp            = yaw_cfg.kp;
            yaw_gains.kd            = yaw_cfg.kd;
            yaw_gains.max_comp_rad_s      = yaw_cfg.max_comp_rad_s;
            yaw_gains.cmd_deadband_rad_s  = yaw_cfg.cmd_deadband_rad_s;
            yaw_comp.setGains(yaw_gains);
            yaw_comp.reset();
            log_inf("[chassis] yaw comp %s: Kp=%.2f Kd=%.3f max=%.2f deadband=%.2f rad/s",
                    yaw_enabled ? "ON" : "OFF",
                    static_cast<double>(yaw_gains.kp),
                    static_cast<double>(yaw_gains.kd),
                    static_cast<double>(yaw_gains.max_comp_rad_s),
                    static_cast<double>(yaw_gains.cmd_deadband_rad_s));
        }

        // ---- 急停 -----------------------------------------------------------
        if (chassis_cmd::isEmergencyStopped())
        {
            for (auto& wheel : wheels)
                wheel.disable();
            if (!estop_logged)
            {
                estop_logged = true;
                log_wrn("[chassis] EMERGENCY STOP latched "
                        "(send 'resume' to clear)");
            }
            snapshot.timestamp_ms = static_cast<std::uint32_t>(HAL_GetTick());
            state::write(snapshot);
            island::stopAll();
            island::poll(dt_s);   // must run so CAN3 actually sends a zero-current frame
            DjiM3508Motor::flushBus(&hfdcan2);
            frame_sync();
            continue;
        }
        estop_logged = false;

        // ---- 故障监控 -------------------------------------------------------
        if (chassis_fault::step(fault_monitor, wheels, snapshot, now_ms))
        {
            // 故障激活期间持续复位航向补偿，防止故障恢复后回放旧目标角
            if (fault_monitor.flags != 0)
                yaw_comp.reset();
            island::stopAll();
            island::poll(dt_s);   // must run so CAN3 actually sends a zero-current frame
            DjiM3508Motor::flushBus(&hfdcan2);
            frame_sync();
            continue;
        }

        // ---- 遥控/键鼠输入、位置保持、单轮保持 ----------------------------
        WheelSpeeds wheel_targets{};
        bool drive_all = false;
        if (chassis_remote::step(remote_state, wheels, solver,
                                  yaw_comp, yaw_enabled, yaw_gains,
                                  snapshot, dt_s, now_ms,
                                  wheel_targets, drive_all))
        {
            // chassis_remote 已完成 state::write + flushBus
            // 进入锁定/保护态时登岛机构也必须立刻卸力（否则 CAN3 电机保持上次电流）
            island::stopAll();
            island::poll(dt_s);
            frame_sync();
            continue;
        }

        // ---- Shell speed_rad_s 覆写 ----------------------------------------
        const chassis_cmd::Request request = chassis_cmd::poll();
        if (request.mode == chassis_cmd::Mode::speed_rad_s)
        {
            for (std::size_t i = 0; i < std::size(wheels); ++i)
                if (request.drives(static_cast<std::uint8_t>(i)))
                    snapshot.target_speed_rad_s[i] = request.values[i];
        }

        if (drive_all)
            for (std::size_t i = 0; i < std::size(wheels); ++i)
                snapshot.target_speed_rad_s[i] = wheel_targets[i];

        // ---- 电机控制环 -----------------------------------------------------
        for (std::size_t i = 0; i < std::size(wheels); ++i)
        {
            auto& wheel = wheels[i];

            if (drive_all)
            {
                wheel.enable();
                const float cmd = speedWithDeadband(wheel_targets[i]);
                // 目标为 0 时每周期清速度环积分：只用 P 项刹车，停得干脆，
                // 不会因为残余积分先冲过头再反着补回来
                if (chassis_def::kResetIntegralOnZeroTarget && cmd == 0.0f)
                    wheel.resetControl();
                wheel.setSpeedRadPerSec(cmd);
                wheel.updateControl(dt_s);
                continue;
            }

            if (request.mode == chassis_cmd::Mode::off ||
                !request.drives(static_cast<std::uint8_t>(i)))
            {
                wheel.disable();
                continue;
            }

            wheel.enable();
            const float target = request.values[i];
            if (request.mode == chassis_cmd::Mode::current_a)
                wheel.setCurrentA(target);
            else
            {
                wheel.setSpeedRadPerSec(speedWithDeadband(target));
                wheel.updateControl(dt_s);
            }
        }

        if (request.mode != chassis_cmd::Mode::off &&
            static_cast<std::int32_t>(now_ms - next_log_ms) >= 0)
        {
            auto& driven = wheels[request.wheel];
            const auto fb  = driven.feedback();
            const auto ext = driven.extendedFeedback();
            log_inf("[chassis] SHELL spd=%7.2f rad/s cur=%+6.2f A "
                    "temp=%2uC err=%s%s",
                    static_cast<double>(fb.speed_rad_s),
                    static_cast<double>(fb.current_a),
                    static_cast<unsigned>(ext.temperature_c),
                    driven.statusStr(),
                    driven.isOnline() ? "" : " (offline)");
            next_log_ms = now_ms + chassis_def::kLogIntervalMs;
        }

        // ---- 状态写出 -------------------------------------------------------
        snapshot.timestamp_ms = static_cast<std::uint32_t>(HAL_GetTick());
        state::write(snapshot);

        {
            ChassisCommandState cmd_state{};
            cmd_state.mode      = static_cast<std::uint8_t>(request.mode);
            cmd_state.wheel     = request.wheel;
            cmd_state.loop_mode = chassis_cmd::loopMode();
            cmd_state.estop     = chassis_cmd::isEmergencyStopped();
            cmd_state.target    = request.value;
            for (std::size_t i = 0; i < std::size(wheels); ++i)
            {
                cmd_state.speed_kp[i]             = wheels[i].velocityKp();
                cmd_state.speed_ki[i]             = wheels[i].velocityKi();
                cmd_state.speed_kd[i]             = wheels[i].velocityKd();
                cmd_state.speed_integral_limit[i] = wheels[i].velocityIntegralLimit();
                cmd_state.speed_max_output[i]     = wheels[i].velocityMaxOutput();
            }
            cmd_state.yaw_enabled  = yaw_enabled;
            cmd_state.yaw_holding  = remote_state.yaw_holding_dbg;
            cmd_state.yaw_target   = remote_state.yaw_target_dbg;
            cmd_state.yaw_current  = remote_state.yaw_current_dbg;
            cmd_state.yaw_error    = remote_state.yaw_error_dbg;
            cmd_state.yaw_comp     = remote_state.yaw_comp_dbg;
            cmd_state.spin_omega   = chassis_remote::spinOmegaDebug();
            cmd_state.spin_cap     = chassis_remote::spinCapDebug();
            cmd_state.timestamp_ms = static_cast<std::uint32_t>(HAL_GetTick());
            state::write(cmd_state);
        }

        // ---- 登岛机构 -------------------------------------------------------
        island::poll(dt_s);

        DjiM3508Motor::flushBus(&hfdcan2);
        frame_sync();
    }
}
