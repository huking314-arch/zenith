// 底盘任务主循环（精简版）：初始化 → 故障监控 → 遥控/键鼠 → 电机输出。
// 状态机和故障逻辑已分别移入 chassis_remote.cpp / chassis_fault.cpp。

#include "chassis_task.hpp"
#include "ChassisPowerLimiter.hpp"
#include "chassis_cmd.hpp"
#include "chassis_def.hpp"
#include "chassis_fault.hpp"
#include "chassis_helpers.hpp"
#include "chassis_remote.hpp"
#include "tactical_state.hpp"
#include "cmd_queue.hpp"
#include "cmsis_os2.h"
#include "dji_m3508.hpp"
#include "fdcan.h"
#include "island.hpp"
#include "logging.h"
#include "power_outer.hpp"
#include "referee.hpp"
#include "state.hpp"
#include "supercap.hpp"
#include "ui_dashboard.hpp"
#include <algorithm>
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
    static zenith::power::ChassisPowerLimiter power_limiter{};

    // DWT 计时器（measureDt 依赖）
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0;
    DWT->CTRL  |= DWT_CTRL_CYCCNTENA_Msk;

    // CAN2 上有三类设备，全部注册完才 initBus（滤波器范围在那时固化）：
    //   底盘 0x201..0x204（wheels[] 已在上方构造）→ 登岛 0x205..0x208 → 超电 0x100
    if (!island::init())
        log_err("[chassis] island init failed (0x205..0x208 not registered)");
    if (!supercap::init())
        log_err("[chassis] supercap init failed (0x100 not registered)");

    if (!motor::MotorBase::initBus(&hfdcan2))
    {
        log_err("[chassis] FDCAN2 init failed");
        osThreadExit();
    }

    // 裁判系统走 USART1（PM02 的 User 口），与 CAN 无关，单独初始化
    if (!referee::init())
        log_err("[chassis] referee init failed (USART1)");

    // 自定义 UI：清掉上一局的残留图层，然后起独立任务刷新
    ui_dashboard::init();
    (void)ui_dashboard::startTask();

    log_inf("[chassis] idle: waiting for commands "
            "(motor / motor_vel / bmotor / bmotor_vel)");

    std::uint32_t next_log_ms = 0;
    bool estop_logged = false;

    // 固定节拍：按绝对 tick 累加防漂移，落后一拍重新对齐、不追赶（追赶会打乱 dt）
    std::uint32_t next_tick = osKernelGetTickCount() + chassis_def::kPeriodTicks;
    const auto frame_sync = [&next_tick]
    {
        next_tick += chassis_def::kPeriodTicks;
        if (static_cast<std::int32_t>(osKernelGetTickCount() - next_tick) > 0)
            next_tick = osKernelGetTickCount() + chassis_def::kPeriodTicks;
        osDelayUntil(next_tick);
    };

    // 验收用观测：1 s 窗口统计反馈频率，DWT 统计控制周期
    std::uint32_t                rx_hz_window_ms = osKernelGetTickCount();
    std::array<std::uint32_t, 4> rx_count_prev{};
    std::array<std::uint16_t, 4> feedback_hz{};
    float dt_ms_avg = static_cast<float>(chassis_def::kPeriodMs);

    // =========================================================================
    for (;;)
    {
        const float         dt_s   = measureDt();
        const std::uint32_t now_ms = osKernelGetTickCount();

        // 超电：放在最前面，保证任何 early-return（FAULT_SAFE 等）都不会漏发 0x001
        // ——超电超过 1 s 收不到控制帧会进 CAN 离线保护。
        supercap::poll(now_ms);

        // 裁判系统：每 5 帧（100 Hz）收一次就够，0x0201/0x0202 本身是 10 Hz
        static std::uint8_t s_referee_div = 0;
        if (++s_referee_div >= 5)
        {
            s_referee_div = 0;
            referee::poll();

            // SC6：「只降不升」的功率上限守卫。
            //   DATA[2] = min(clamp(裁判下发值, 30, 255), 本队硬上限)
            // 裁判下发 80 W（测试模式）时仍是 50 W；只有规则下调到 45 W 这类
            // 情况才会真正收紧。裁判离线 / 上报 0 时保持当前值，绝不发 0。
            if (chassis_cmd::refLimitEnabled())
            {
                const auto ref = state::get<RefereeState>();
                static std::uint8_t s_applied = 0;
                // ref_sim：台架模拟裁判上限（0 = 关闭）。用于 SC6 压测 (e) 验证切换。
                const std::uint16_t sim_w = chassis_cmd::refSimW();
                const bool sim_active = sim_w != 0U;
                if (sim_active || (ref.online && ref.chassis_power_limit_w != 0U))
                {
                    const std::uint16_t source_w =
                        sim_active ? sim_w : ref.chassis_power_limit_w;
                    const auto clamped = static_cast<std::uint8_t>(
                        std::min<std::uint16_t>(source_w,
                                                chassis_def::kTeamChassisLimitW));
                    // 300 W/s 斜坡：10 Hz 更新一次 → 每拍最多 30 W
                    constexpr std::uint8_t kSlewW = 30;
                    std::uint8_t target = clamped;
                    if (s_applied == 0U)
                        s_applied = target;
                    else if (static_cast<int>(target) - static_cast<int>(s_applied) > kSlewW)
                        target = static_cast<std::uint8_t>(s_applied + kSlewW);
                    else if (static_cast<int>(s_applied) - static_cast<int>(target) > kSlewW)
                        target = static_cast<std::uint8_t>(s_applied - kSlewW);
                    if (target != s_applied)
                    {
                        s_applied = target;
                        supercap::setPowerLimit(target);
                        log_inf("[cap_ref] DATA[2] -> %u W (%s %u W, team cap %u W)",
                                static_cast<unsigned>(target),
                                sim_active ? "sim" : "referee",
                                static_cast<unsigned>(source_w),
                                static_cast<unsigned>(chassis_def::kTeamChassisLimitW));
                    }
                }
            }

            // SC6：裁判在线状态 + 缓冲能量同步给超电安全模块（无论 cap_ref 开关）。
            // setRefereeOnline / setBufferEnergy 影响 safety::evaluate 的裁判离线
            // 回退路径，必须每次裁判 poll 后都更新，不能只在 cap_ref=ON 时才写。
            {
                const auto ref = state::get<RefereeState>();
                supercap::setRefereeOnline(ref.online);
                supercap::setBufferEnergy(static_cast<float>(ref.buffer_energy_j));
            }
        }

        // UI 仪表盘由独立任务刷新，不在这里占用控制周期

        // 超电失联报警：**曾经连上过**、且连续 800 ms 收不到 0x100 才报警。
        // 两个防抖都很关键（之前都会导致"一直响"）：
        //   1) 800 ms 迟滞：链路抖动几百毫秒不算掉线；
        //   2) 计时器只前进、不前移：即使反复掉线，也最多每 2 s 响一次。
        {
            constexpr std::uint32_t kCapLostMs        = 800;
            constexpr std::uint32_t kCapAlarmPeriodMs = 2000;
            static std::uint32_t next_cap_beep_ms = 0;

            const bool lost = supercap::everSeen() && !supercap::isOnline(kCapLostMs);
            if (chassis_cmd::alarmSound() && supercap::alarmEnabled() && lost &&
                (next_cap_beep_ms == 0 ||
                 static_cast<std::int32_t>(now_ms - next_cap_beep_ms) >= 0))
            {
                chassis_cmd::noteAlarmSource(2);
                (void)cmd::push(BuzzerCmd{.tone = 3, .times = 1, .duration = 80});
                next_cap_beep_ms = now_ms + kCapAlarmPeriodMs;
            }
        }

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

        // 每轮实测反馈频率（1 s 窗口）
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

        // 控制周期实测（一阶低通，α=0.05）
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
            island::poll(dt_s);   // must run so the 0x1FF group sends a zero-current frame
            DjiM3508Motor::flushGroup(&hfdcan2, chassis_def::kCanTxGroupId);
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
            island::poll(dt_s);   // must run so the 0x1FF group sends a zero-current frame
            DjiM3508Motor::flushGroup(&hfdcan2, chassis_def::kCanTxGroupId);
            frame_sync();
            continue;
        }

        // ---- 战术状态机（SC6）------------------------------------------------
        // 优先级 + 滞回封装在 tactical::evaluate 里；这里只负责收集输入、
        // 记录跳变日志，并把结果放进 snapshot 供上层（遥控/UI/shell）读取。
        {
            static zenith::tactical::State s_prev = zenith::tactical::State::Normal;
            const auto cap_st = state::get<SuperCapState>();
            const auto ref_st = state::get<RefereeState>();
            zenith::tactical::Input tin{};
            tin.fault_safe = snapshot.fault_active;
            tin.cap_online = cap_st.online;
            tin.cap_available = cap_st.available;
            tin.referee_online = ref_st.online;
            tin.boost_gear = supercap::boostEnabled();
            tin.climb = island::onlineMask() != 0U;
            tin.energy_pct = cap_st.energy_pct;
            tin.buffer_energy_j = ref_st.buffer_energy_j;
            tin.referee_age_ms = ref_st.online ? ref_st.robot_status_age_ms : 0xFFFFFFFFU;
            const auto now_state = zenith::tactical::evaluate(tin);
            if (now_state != s_prev)
            {
                log_inf("[tactical] %s -> %s (energy=%u%% buf=%uJ cap=%u ref=%u)",
                        zenith::tactical::name(s_prev),
                        zenith::tactical::name(now_state),
                        static_cast<unsigned>(tin.energy_pct),
                        static_cast<unsigned>(tin.buffer_energy_j),
                        tin.cap_online ? 1U : 0U, tin.referee_online ? 1U : 0U);
                s_prev = now_state;
            }
            snapshot.tactical_state = static_cast<std::uint8_t>(now_state);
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
            // 进入锁定/保护态时登岛机构也必须立刻卸力（否则 ESC5..8 保持上次电流）
            island::stopAll();
            island::poll(dt_s);
            // 这条路径不走功率限制器，但**仍要发布功率状态**，否则
            // cap_pwr_stat / VOFA 的功率通道会一直停在旧值（实测 age 到 4.6 s）。
            {
                PowerLimitState pls{};
                const auto decision = supercap::powerDecision();
                pls.p_target_w = decision.target_w;
                pls.p_ref_w = static_cast<float>(supercap::powerLimit());
                pls.boost_eff_w = decision.boost_w;
                pls.energy_pct = static_cast<float>(state::get<SuperCapState>().energy_pct);
                pls.scale_factor = 1.0f;
                pls.timestamp_ms = static_cast<std::uint32_t>(HAL_GetTick());
                state::write(pls);
            }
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
        // 功率观测量：每周期都发布，否则没推杆时 cap_pwr_stat 会读到全零
        // （state 默认值），并显示成 "P_target=0 / age=开机时长" 的假数据。
        PowerLimitState pls{};
        // Slew the local target so switching the boost gear cannot create a
        // one-cycle jump in the current limiter or in the speed-loop demand.
        static float p_target_slew_w = 60.0f;
        const auto decision = supercap::powerDecision();
        const float requested_p_target = decision.target_w;
        constexpr float kTargetSlewWPerS = 300.0f;
        const float slew_dt = (std::isfinite(dt_s) && dt_s > 0.0f) ? dt_s : 0.0f;
        const float max_step = kTargetSlewWPerS * slew_dt;
        // A cutoff must bypass both ramp-down and any positive PI correction.
        if (requested_p_target <= 0.0f)
            p_target_slew_w = 0.0f;
        else
            p_target_slew_w += std::clamp(requested_p_target - p_target_slew_w,
                                         -max_step, max_step);

        // SC5 慢速外环：用超电实测功率校正模型稳态漂移（默认 OFF）。
        // motor_power_w 只有在超电在线且上报有效时才可信。
        const auto sc_now = state::get<SuperCapState>();
        const bool measured_ok = requested_p_target > 0.0f && sc_now.online && (sc_now.motor_power_w > 0U);
        power_outer::update(static_cast<float>(sc_now.motor_power_w),
                            p_target_slew_w, measured_ok,
                            state::get<ChassisState>().fault_active, slew_dt);
        const float p_target_now = requested_p_target <= 0.0f ? 0.0f :
            std::max(0.0f, power_outer::applyW(std::max(0.0f, p_target_slew_w)));
        pls.p_target_w          = p_target_now;
        pls.p_ref_w             = static_cast<float>(supercap::powerLimit());
        pls.boost_eff_w         = decision.boost_w;
        pls.energy_pct          = static_cast<float>(state::get<SuperCapState>().energy_pct);
        pls.scale_factor        = 1.0f;
        pls.timestamp_ms        = static_cast<std::uint32_t>(HAL_GetTick());
        // SC5 外环观测量默认值（drive_all 路径会覆盖）
        pls.p_eff_w             = p_target_now;
        pls.p_meas_lpf_w        = power_outer::diag().filtered_w;
        pls.outer_correction_w  = -power_outer::trimW();   // 负号：trim 为正时降低目标
        pls.outer_loop_on       = power_outer::enabled();

        // drive_all 分支：遥控/小陀螺，走功率限制器。
        static bool last_was_limited = false;
        // 其余分支（Shell 单轮命令）直接写电流/速度，不走限制器（调试用途，不限功）。
        if (drive_all)
        {
            // 1. 对 4 轮运行速度 PID，只算电流、不写槽。
            std::array<float, 4> cmd_a{};
            std::array<float, 4> rotor_rpm{};
            for (std::size_t i = 0; i < std::size(wheels); ++i)
            {
                auto& wheel = wheels[i];
                wheel.enable();
                const float cmd = speedWithDeadband(wheel_targets[i]);
                // 真实转速永远要读，即使本帧不出力（功率模型需要它算空载项）
                rotor_rpm[i] = static_cast<float>(wheel.extendedFeedback().rotor_rpm);
                if (chassis_def::kResetIntegralOnZeroTarget && cmd == 0.0f)
                {
                    // 目标为 0 但车还在动：让速度环出反向电流制动，不能直接断电，
                    // 否则松杆后靠地面摩擦慢慢停，会滑出去一段距离。
                    const float measured = wheel.feedback().speed_rad_s;
                    if (std::fabs(measured) > chassis_def::kStopSpeedRadS)
                    {
                        wheel.setSpeedRadPerSec(0.0f);
                        wheel.applyVelocityCap(chassis_def::kBrakeCurrentA);
                        cmd_a[i] = wheel.computeCurrentA(dt_s, false);
                        continue;
                    }
                    // 已经基本停住：清积分 + 断电流，避免残余积分带来的蠕动
                    wheel.resetControl();
                    wheel.applyVelocityCap(-1.0f);   // 恢复基准
                    cmd_a[i] = 0.0f;
                    continue;
                }
                wheel.setSpeedRadPerSec(cmd);
                if (!last_was_limited)
                    wheel.applyVelocityCap(-1.0f);   // 解除上周期收紧的钳位
                cmd_a[i] = wheel.computeCurrentA(dt_s, last_was_limited);
            }

            // 2. 把安培换算成 C620 raw，送进功率限制器。
            const float kInv = 1.0f / motor::kC620AmpsPerCount;
            std::array<float, 4> cmd_raw{};
            for (std::size_t i = 0; i < 4; ++i)
                cmd_raw[i] = cmd_a[i] * kInv;

            const float p_target = p_target_now;
            const auto lim = power_limiter.limit(cmd_raw, rotor_rpm, p_target);

            // 3. 写回槽位；限幅时把 PID 钳位收紧到本帧允许值，供下一帧使用。
            for (std::size_t i = 0; i < std::size(wheels); ++i)
            {
                const float limited_a = lim.limitedrawcurrent[i] * motor::kC620AmpsPerCount;
                if (lim.was_limited)
                    wheels[i].applyVelocityCap(std::abs(limited_a));
                wheels[i].commitCurrentA(limited_a);
            }
            last_was_limited = lim.was_limited;
            if (!last_was_limited)
                for (auto& wheel : wheels)
                    wheel.applyVelocityCap(-1.0f);

            // 4. 填入功率观测量（发布统一放在 if/else 之后）。
            pls.p_target_w       = p_target;
            pls.p_pred_initial_w = lim.predictedinitialpower_w;
            pls.p_pred_limited_w    = lim.predictedlimitedpower_w;
            pls.scale_factor        = lim.scale_factor;
            pls.was_limited         = lim.was_limited;
            pls.cmd_raw             = cmd_raw;
            pls.limited_raw         = lim.limitedrawcurrent;
            // SC5 外环观测量（drive_all 路径最终值）
            pls.p_eff_w             = p_target_now;
            pls.p_meas_lpf_w        = power_outer::diag().filtered_w;
            pls.outer_correction_w  = -power_outer::trimW();
            pls.outer_loop_on       = power_outer::enabled();
        }
        else
        {
            // Shell 单轮命令路径：不走功率限制器。
            last_was_limited = false;
            for (std::size_t i = 0; i < std::size(wheels); ++i)
            {
                auto& wheel = wheels[i];
                // 解除 drive_all 时把 PID 上限恢复到基准值
                wheel.applyVelocityCap(wheel.velocityBaseMaxOutput());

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
        }

        // 功率观测量每周期发布（未驱动时 was_limited=false、电流全 0）。
        state::write(pls);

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

        DjiM3508Motor::flushGroup(&hfdcan2, chassis_def::kCanTxGroupId);
        frame_sync();
    }
}
