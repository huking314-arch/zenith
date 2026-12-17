// 底盘遥控/键鼠输入处理实现：拨轮分区、子模式切换、键鼠驾驶、
// 位置保持、单轮角度保持、登墙翻转（wall_flip）。

#include "chassis_remote.hpp"
#include "chassis_cmd.hpp"
#include "chassis_def.hpp"
#include "tactical_state.hpp"
#include "cmd_queue.hpp"
#include "cmsis_os2.h"
#include "dji_m3508.hpp"
#include "fdcan.h"
#include "logging.h"
#include "power_outer.hpp"
#include "state.hpp"
#include "supercap.hpp"
#include <cmath>

namespace chassis_remote {

namespace {

// 小陀螺波形状态。只有 chassis 任务调用 step()，不需要加锁。
// 相位用累加实现（不用 now_ms 直接算正弦，32 位 tick 大了会丢精度）。
chassis_cmd::SpinTuning g_spin_tuning{};
bool  g_spin_tuning_init = false;
float g_spin_phase       = 0.0f;
bool  g_spin_entered     = false;
float g_spin_omega       = 0.0f;   // 上一周期实际下发的自转角速度（用于斜率限制）
float g_spin_cap_dbg     = 0.0f;   // 本周期预算算出的自转上限（调试用）

/// 航向补偿：把遥控指令的 vw 经 YawCompensator 修正后返回。
algo::ChassisTwist applyYaw(algo::ChassisTwist twist,
                             float dt,
                             algo::YawCompensator& yaw_comp,
                             bool yaw_enabled,
                             const algo::YawGains& yaw_gains,
                             State& s)
{
    const auto imu = state::get<ImuState>();
    const float yaw_now = algo::wrapToPi(imu.euler_angle.yaw * chassis_def::kYawSign);
    s.yaw_current_dbg = yaw_now;

    if (!yaw_enabled)
    {
        s.yaw_target_dbg  = yaw_now;
        s.yaw_error_dbg   = 0.0f;
        s.yaw_comp_dbg    = 0.0f;
        s.yaw_holding_dbg = false;
        return twist;
    }

    const float gyro_z  = imu.gyro.z * chassis_def::kYawSign;
    const float vw_out  = yaw_comp.update(twist.vw_rad_s, yaw_now, gyro_z, dt);

    s.yaw_target_dbg  = yaw_comp.targetRad();
    s.yaw_error_dbg   = algo::wrapToPi(s.yaw_target_dbg - yaw_now);
    s.yaw_comp_dbg    = vw_out - twist.vw_rad_s;
    s.yaw_holding_dbg = yaw_comp.holding() &&
                        (std::fabs(twist.vw_rad_s) <= yaw_gains.cmd_deadband_rad_s);
    twist.vw_rad_s = vw_out;
    return twist;
}

/// wall_flip：ESC1 相对定位（位置环串速度环，到位或超时停止）。
/// 返回 true 表示本帧已处理（调用方应 flush + continue）。
bool handleWallFlip(motor::DjiM3508Motor (&wheels)[4],
                    ChassisState& snapshot,
                    float dt_s,
                    std::uint32_t now_ms)
{
    const chassis_cmd::Request request = chassis_cmd::poll();
    if (request.mode != chassis_cmd::Mode::wall_flip || !request.drives(0))
        return false;

    constexpr float kOnWallTimeS  = 0.25f;
    constexpr float kPosDeadband  = 0.006f;
    constexpr std::uint32_t kTimeoutMs = 3000;
    constexpr float kCreepRadS    = 1.2f;

    static std::uint32_t flip_seen    = 0;
    static float         flip_target  = 0.0f;
    static float         flip_base    = 0.0f;
    static bool          flip_base_valid = false;
    static float         flip_delta   = 0.0f;
    static std::uint32_t flip_start_ms = 0;

    if (flip_seen != request.expire_ms)
    {
        flip_seen  = request.expire_ms;
        flip_delta = request.value;
        if (!flip_base_valid)
        {
            flip_base       = snapshot.position_rad[0];
            flip_base_valid = true;
        }
        flip_target    = flip_base + flip_delta;
        flip_base      = flip_target;
        flip_start_ms  = now_ms;
        log_inf("[onwall] start: delta=%.3f rad -> target %.3f rad",
                static_cast<double>(flip_delta), static_cast<double>(flip_target));
    }

    const float pos     = snapshot.position_rad[0];
    float       err     = flip_target - pos;
    const float abs_err = (err < 0.0f) ? -err : err;
    const float abs_delta = (flip_delta < 0.0f) ? -flip_delta : flip_delta;
    float       max_rate = abs_delta / kOnWallTimeS * 1.5f;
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
        motor::DjiM3508Motor::flushGroup(&hfdcan2, chassis_def::kCanTxGroupId);
        return true;
    }

    float vel = err * 10.0f;
    if (vel >  max_rate) vel =  max_rate;
    if (vel < -max_rate) vel = -max_rate;
    if (vel >= 0.0f && vel <  kCreepRadS) vel =  kCreepRadS;
    else if (vel < 0.0f && vel > -kCreepRadS) vel = -kCreepRadS;

    wheels[0].enable();
    wheels[0].setSpeedRadPerSec(vel);
    wheels[0].updateControl(dt_s);
    snapshot.target_speed_rad_s[0] = vel;
    for (std::size_t i = 1; i < std::size(wheels); ++i)
        wheels[i].disable();

    state::write(snapshot);
    motor::DjiM3508Motor::flushGroup(&hfdcan2, chassis_def::kCanTxGroupId);
    return true;
}

} // anonymous namespace

constexpr bool freshFrame(std::uint32_t now, std::uint32_t last)
{
    return now - last <= 100U;
}

static_assert(freshFrame(4, 0xfffffff0U) && freshFrame(100, 0) && !freshFrame(101, 0));
static_assert([] {
    DriveGate gate;
    if (gate.accept(true, true, false, false)) return false;
    if (!gate.accept(true, true, false, true)) return false;
    if (!gate.accept(true, true, false, false)) return false;
    if (gate.accept(false, true, false, true)) return false;
    if (gate.accept(true, true, false, true)) return false;
    if (gate.accept(true, false, true, false)) return false;
    if (gate.accept(true, true, false, true)) return false;
    if (gate.accept(true, false, true, true)) return false;
    if (gate.accept(true, true, false, false)) return false;
    return gate.accept(true, true, false, true);
}());

void disarm(State& s, algo::YawCompensator& yaw)
{
    s.sub_mode = 0;
    s.gate.lock();
    s.was_bench = false;
    s.wheel_hold_init = false;
    s.pos_hold_active = s.pos_hold_correcting = false;
    s.pos_hold_arm_ms = 0;
    s.kb_gear = 0;
    s.kb_prev_ctrl = s.kb_prev_shift = false;
    s.prev_trigger = s.prev_rbtn = s.prev_lbtn = s.prev_pause = false;
    g_spin_entered = false;
    g_spin_omega = g_spin_phase = g_spin_cap_dbg = 0.0f;
    yaw.reset();
    chassis_cmd::setBenchOverride(false);
}

bool step(State& s,
          motor::DjiM3508Motor (&wheels)[4],
          algo::MecanumSolver& solver,
          algo::YawCompensator& yaw_comp,
          bool yaw_enabled,
          algo::YawGains& yaw_gains,
          ChassisState& snapshot,
          float dt_s,
          std::uint32_t now_ms,
          WheelSpeeds& wheel_targets,
          bool& drive_all)
{
    drive_all = false;

    // 离开 SPIN 时清标记，下次进入从头开始计相位；同时把调试量归零，
    // 否则 chassis 会一直显示上一次退出时的小陀螺转速。
    if (s.sub_mode != 1)
    {
        g_spin_entered = false;
        g_spin_omega   = 0.0f;
        g_spin_cap_dbg = 0.0f;
    }

    auto remote = state::get<RemoteState>();
    // Check the HAL clock directly even if the receiver task has stalled.
    remote.online = remote.online && freshFrame(HAL_GetTick(), remote.last_rx_ms);
    // Also detect a missed interval if both tasks resumed on a new frame.
    if (remote.online && s.remote_was_online && !freshFrame(remote.last_rx_ms, s.last_frame_ms))
        remote.online = false;
    if (remote.online) s.last_frame_ms = remote.last_rx_ms;
    const bool lost = !remote.online && s.remote_was_online;
    if (lost)
    {
        for (auto& wheel : wheels) wheel.disable();
        motor::DjiM3508Motor::flushGroup(&hfdcan2, chassis_def::kCanTxGroupId);
        disarm(s, yaw_comp);
    }

    // 航向补偿默认跟着档位走（S 档开）。yaw_follow off 之后就不再覆盖，
    // 由 yaw_switch on|off 手动决定，任意档位都能用。
    if (remote.online && chassis_cmd::yawFollow())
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

    // 断线判定带 300 ms 防抖：换档位时遥控可能短暂丢帧，
    // 不能一丢帧就播小星星（之前换档就响就是这个原因）。
    constexpr std::uint32_t kLossDebounceMs = 300u;
    if (!remote.online)
    {
        if (s.offline_since_ms == 0)
            s.offline_since_ms = now_ms;
        const bool long_enough =
            static_cast<std::uint32_t>(now_ms - s.offline_since_ms) >= kLossDebounceMs;
        if (long_enough && !s.loss_announced)
        {
            s.loss_announced        = true;
            s.melody_index          = 0;
            s.melody_next_ms        = now_ms;
            s.remote_lost_led_until = now_ms + 2000u;
            state::write(LedState{true, 0, 200, 0});
            log_wrn("[chassis] remote lost: motors off (playing xiaoxingxing, green flash)");
        }
    }
    else
    {
        if (s.loss_announced)
            log_inf("[chassis] remote back online (switch=%u)",
                    static_cast<unsigned>(remote.switch_state));
        s.offline_since_ms = 0;
        s.loss_announced   = false;
    }
    s.remote_was_online = remote.online;

    // 小星星旋律（尊重 buzzer off：静音时不排队）
    if (chassis_cmd::alarmSound() && s.melody_index < kTwinkleCount)
    {
        if (static_cast<std::int32_t>(now_ms - s.melody_next_ms) >= 0)
        {
            const MelodyNote& note = kTwinkle[s.melody_index++];
            chassis_cmd::noteAlarmSource(3);
            (void)cmd::push(BuzzerCmd{.tone = note.tone, .times = 1,
                                       .duration = note.duration});
            s.melody_next_ms = now_ms + note.duration + note.gap;
        }
    }

    if (s.remote_lost_led_until != 0 &&
        static_cast<std::int32_t>(now_ms - s.remote_lost_led_until) >= 0)
    {
        s.remote_lost_led_until = 0;
        state::write(LedState{false, 0, 0, 0});
    }

    const auto stop = [&]() {
        for (auto& wheel : wheels) wheel.disable();
        snapshot.target_speed_rad_s.fill(0.0f);
        motor::DjiM3508Motor::flushGroup(&hfdcan2, chassis_def::kCanTxGroupId);
        snapshot.timestamp_ms = HAL_GetTick();
        state::write(snapshot);
        return true;
    };
    const bool bench = chassis_cmd::benchOverride();
    if (!bench && s.was_bench)
        disarm(s, yaw_comp);
    s.was_bench = bench;
    if (!bench)
    {
        if (!remote.online)
        {
            if (!lost) return stop();
            snapshot.target_speed_rad_s.fill(0.0f);
            snapshot.timestamp_ms = HAL_GetTick();
            state::write(snapshot);
            return true;
        }
        const bool neutral = remote.ry == 0 && remote.rx == 0 && remote.lx == 0 &&
            remote.ly == 0 && !remote.trigger && !remote.custom_left && !remote.custom_right &&
            !remote.pause_btn && !remote.key_mask && !remote.mouse_x;
        const bool drive = remote.switch_state == chassis_def::kChassisSwitch;
        if (!drive && s.gate.stage == DriveGate::Stage::ready)
            disarm(s, yaw_comp);
        if (!s.gate.accept(remote.online, drive, remote.switch_state <= 1U, neutral))
            return stop();
    }
    if (handleWallFlip(wheels, snapshot, dt_s, now_ms)) return true;
    const bool use_remote = remote.online && !bench;

    // ---- 拨轮分区（带迟滞）+ 按键上升沿 ------------------------------------
    if (use_remote)
    {
        const float dial  = remote.wheel;
        const int prev_zone = s.dial_zone;
        if (s.dial_zone == 2)
        {
            if (dial < 0.32f) s.dial_zone = (dial < -0.32f) ? 0 : 1;
        }
        else if (s.dial_zone == 0)
        {
            if (dial > -0.32f) s.dial_zone = (dial > 0.32f) ? 2 : 1;
        }
        else
        {
            if      (dial >  0.40f) s.dial_zone = 2;
            else if (dial < -0.40f) s.dial_zone = 0;
        }
        if (s.dial_zone != prev_zone)
            log_inf("[mode] dial zone %d -> %d (dial=%.2f)", prev_zone, s.dial_zone,
                    static_cast<double>(dial));

        const bool trig_edge = (remote.trigger      != 0) && !s.prev_trigger;
        const bool rbtn_edge = (remote.custom_right  != 0) && !s.prev_rbtn;
        const bool lbtn_edge = (remote.custom_left   != 0) && !s.prev_lbtn;
        const bool pause_edge = (remote.pause_btn    != 0) && !s.prev_pause;
        s.prev_trigger = (remote.trigger      != 0);
        s.prev_rbtn    = (remote.custom_right  != 0);
        s.prev_lbtn    = (remote.custom_left   != 0);
        s.prev_pause   = (remote.pause_btn     != 0);

        if (trig_edge) log_inf("[mode] trigger pressed (zone=%d)", s.dial_zone);
        if (rbtn_edge) log_inf("[mode] right button pressed");
        if (lbtn_edge) log_inf("[mode] left button pressed");

        // S 档下暂停键：切换"超电加速档"（P_target = DATA[2] + boost）。
        // 只在自动模式下有意义；能量门限由 supercap::effectiveBoostW() 处理。
        //
        // SC6：战术状态禁止时在**遥控层**就拒绝，而不是只让安全层把 boost 收敛
        // 成 0（否则界面上还在显示 BOOST，操作者会以为已经切了档）。
        const auto tac_now = static_cast<zenith::tactical::State>(snapshot.tactical_state);
        if (pause_edge && zenith::tactical::gearLocked(tac_now))
        {
            log_wrn("[cap] boost gear ignored: tactical state %s",
                    zenith::tactical::name(tac_now));
            chassis_cmd::noteAlarmSource(3);
            (void)cmd::push(BuzzerCmd{.tone = 2, .times = 2, .duration = 60});
        }
        else if (pause_edge && remote.switch_state == chassis_def::kChassisSwitch)
        {
            // SC8：整套档位预设切换（常规档 ↔ 加速档）
            const bool next = !supercap::fastGear();
            supercap::applyGearPreset(next);
            log_inf("[cap] gear -> %s (ref=%.0f W boost=%.0f W -> P_target=%.0f W, outer=%s)",
                    next ? "FAST" : "NORMAL",
                    static_cast<double>(supercap::powerLimit()),
                    static_cast<double>(supercap::effectiveBoostW()),
                    static_cast<double>(supercap::effectivePTarget()),
                    power_outer::enabled() ? "ON" : "OFF");
            if (chassis_cmd::alarmSound())
            {
                (void)cmd::push(BuzzerCmd{.tone = static_cast<uint16_t>(next ? 6 : 3),
                                          .times = 2, .duration = 50});
            }
        }

        // S 档下左自定义键：切换超电使能（按一次开，再按一次关）。
        // 只在 S 档生效，避免在 C/N 档误触改变超电状态。
        if (lbtn_edge && remote.switch_state == chassis_def::kChassisSwitch)
        {
            const bool next = !supercap::enabled();
            supercap::setEnable(next);
            log_inf("[cap] supercap %s (left button, DATA[2]=%u W)",
                    next ? "ENABLED" : "DISABLED",
                    static_cast<unsigned>(supercap::powerLimit()));
            // 声音反馈：开=高音 1 声，关=低音 2 声（尊重 sound off 静音）
            // 注意 BuzzerCmd.tone 是 3 位音调编号（1~7），不是频率。
            if (chassis_cmd::alarmSound())
            {
                (void)cmd::push(BuzzerCmd{.tone = 7, .times = 1, .duration = 60});
                if (!next)
                    (void)cmd::push(BuzzerCmd{.tone = 2, .times = 2, .duration = 60});
            }
        }

        // 子模式切换
        if (trig_edge)
        {
            int want = s.sub_mode;
            if      (s.dial_zone == 1) want = 1; // SPIN
            else if (s.dial_zone == 2) want = 2; // KEYBOARD
            else                       want = 3; // GIMBAL
            if (want != s.sub_mode)
            {
                s.sub_mode = want;
                log_inf("[mode] -> %s",
                        (want == 1) ? "SPIN" : (want == 2) ? "KEYBOARD" : "GIMBAL");
            }
        }
        if (rbtn_edge && s.sub_mode != 0)
        {
            s.sub_mode = 0;
            log_inf("[mode] -> CHASSIS");
        }
    }

    // ---- KEYBOARD 模式 ------------------------------------------------------
    if (use_remote && s.sub_mode == 2)
    {
        constexpr std::int16_t kMouseDeadband = 30;

        const bool shift_now = (remote.key_mask & (1u << 4)) != 0u;
        const bool ctrl_now  = (remote.key_mask & (1u << 5)) != 0u;
        if (shift_now && !s.kb_prev_shift) s.kb_gear = (s.kb_gear == 1) ? 0 : 1;
        if (ctrl_now  && !s.kb_prev_ctrl)  s.kb_gear = (s.kb_gear == 2) ? 0 : 2;
        s.kb_prev_shift = shift_now;
        s.kb_prev_ctrl  = ctrl_now;

        float scale = 1.0f;
        if (s.kb_gear == 1) scale = 1.5f;
        else if (s.kb_gear == 2) scale = 0.4f;

        float vx = 0.0f, vy = 0.0f;
        if ((remote.key_mask & (1u << 0)) != 0u) vx += 1.0f;
        if ((remote.key_mask & (1u << 1)) != 0u) vx -= 1.0f;
        if ((remote.key_mask & (1u << 2)) != 0u) vy += 1.0f;
        if ((remote.key_mask & (1u << 3)) != 0u) vy -= 1.0f;

        float mouse_yaw = 0.0f;
        if      (remote.mouse_x >  kMouseDeadband) mouse_yaw =  1.0f;
        else if (remote.mouse_x < -kMouseDeadband) mouse_yaw = -1.0f;

        algo::ChassisTwist twist{
            .vx_m_s   = vx * chassis_def::kRemoteMaxLinearMps * scale,
            .vy_m_s   = vy * chassis_def::kRemoteMaxLinearMps * scale,
            .vw_rad_s = -mouse_yaw * chassis_def::kKeyboardMaxYawRadS,
        };

        // Use the same motor and power limit path as stick commands.
        wheel_targets = cornerToWheel(solver.solve(twist));
        drive_all = true;
        return false;
    }

    // ---- GIMBAL 锁死底盘 ----------------------------------------------------
    if (use_remote && s.sub_mode == 3)
    {
        for (auto& wheel : wheels)
            wheel.disable();
        snapshot.timestamp_ms = now_ms;
        state::write(snapshot);
        motor::DjiM3508Motor::flushGroup(&hfdcan2, chassis_def::kCanTxGroupId);
        return true;
    }

    // ---- 遥控 S 档 / 其他档位 -----------------------------------------------
    if (use_remote)
    {
        // SC8 加速档：平移 / 自转都用轮速上限对应的最大速度
        const bool fast_gear = supercap::fastGear();
        const float max_linear = fast_gear ? chassis_def::kFastMaxLinearMps
                                           : chassis_def::kRemoteMaxLinearMps;
        const float max_yaw = fast_gear ? chassis_def::kFastMaxYawRadS
                                        : chassis_def::kRemoteMaxYawRadS;
        algo::ChassisTwist twist{
            .vx_m_s   =  remote.ry * max_linear,
            .vy_m_s   = -remote.rx * max_linear,
            .vw_rad_s = -remote.lx * max_yaw,
        };

        // 是否在给指令，必须在 applyYaw 之前判断：用补偿后的 twist 会让航向补偿
        // 一输出 vw≠0 就把位置保持打断、参考点丢失。
        const bool sticks_centred = (twist.vx_m_s == 0.0f) &&
                                    (twist.vy_m_s == 0.0f) &&
                                    (twist.vw_rad_s == 0.0f);

        if (s.sub_mode == 1) // SPIN（小陀螺）
        {
            s.pos_hold_active = false;

            // shell 改完立即生效（takeSpin 只返回一次）
            if (!g_spin_tuning_init)
            {
                g_spin_tuning      = chassis_cmd::spin();
                g_spin_tuning_init = true;
            }
            chassis_cmd::SpinTuning new_tuning{};
            if (chassis_cmd::takeSpin(new_tuning))
            {
                g_spin_tuning = new_tuning;
                g_spin_phase  = 0.0f;   // 改波形从 0 相位重新开始
            }
            if (!g_spin_entered)
            {
                g_spin_phase   = 0.0f;  // 每次进入 SPIN 都从头开始
                g_spin_entered = true;
            }

            // 自转角速度波形
            float omega = g_spin_tuning.rate_rad_s;
            bool  has_ripple = (g_spin_tuning.wave != chassis_cmd::SpinWave::constant);
            float phase_sin = 0.0f;
            if (has_ripple)
            {
                constexpr float kTwoPi = 6.283185307179586f;
                if (g_spin_tuning.wave == chassis_cmd::SpinWave::fusion)
                {
                    // Common phase at 0.1 rad/s keeps all three harmonics continuous at wrap.
                    const float p = g_spin_phase;
                    phase_sin = (8.0f * std::sin(7.0f * p) +
                                 5.0f * std::sin(13.0f * p) +
                                 2.0f * std::sin(21.0f * p)) / 15.0f;
                    g_spin_phase += 0.1f * g_spin_tuning.fusion_scale *
                                    (dt_s > 0.020f ? 0.020f : dt_s);
                }
                else
                {
                    phase_sin = std::sin(g_spin_phase);
                    g_spin_phase += kTwoPi * g_spin_tuning.freq_hz * dt_s;
                }
                if (g_spin_phase >= kTwoPi) g_spin_phase -= kTwoPi;
                if (g_spin_tuning.wave == chassis_cmd::SpinWave::sine)
                {
                    omega = g_spin_tuning.amp_rad_s * phase_sin;   // 摆动，会过零
                }
                else
                {
                    // bias：在 [rate, rate+amp] 起伏，下限即 rate
                    omega = g_spin_tuning.rate_rad_s +
                            0.5f * g_spin_tuning.amp_rad_s * (1.0f + phase_sin);
                }
            }

            const auto imu_now = state::get<ImuState>();
            const float yaw_now = algo::wrapToPi(
                imu_now.euler_angle.yaw * chassis_def::kYawSign);
            const float cc = std::cos(-yaw_now);
            const float ss = std::sin(-yaw_now);
            const float vxf = twist.vx_m_s, vyf = twist.vy_m_s;
            twist.vx_m_s   = chassis_def::kSpinTranslateScale * (cc * vxf - ss * vyf);
            twist.vy_m_s   = chassis_def::kSpinTranslateScale * (ss * vxf + cc * vyf);

            // ---- 平移让路，但转速有下限 ----
            // 平移需求轮速 = (|vx|+|vy|)/r，余量 / k 就是自转上限（k = 臂长/轮半径）
            constexpr float kSpinArmRatio =
                (chassis_def::kHalfWheelbaseM + chassis_def::kHalfTrackM) /
                chassis_def::kWheelRadiusM;
            const float trans_v = std::fabs(twist.vx_m_s) + std::fabs(twist.vy_m_s);
            const float trans_wheel = trans_v / chassis_def::kWheelRadiusM;
            const float budget = chassis_def::kMaxWheelRadS *
                                 chassis_def::kSpinWheelBudgetRatio;
            float spin_cap = (budget - trans_wheel) / kSpinArmRatio;
            if (spin_cap < 0.0f)
                spin_cap = 0.0f;

            // 让路顺序：先收窄起伏 → 再降速 → 不低于 kSpinMinRadS
            if (g_spin_tuning.wave == chassis_cmd::SpinWave::bias ||
                g_spin_tuning.wave == chassis_cmd::SpinWave::fusion)
            {
                float amp_eff = g_spin_tuning.amp_rad_s;
                const float room = spin_cap - g_spin_tuning.rate_rad_s;
                if (room <= 0.0f)            amp_eff = 0.0f;      // 一点余量都没有：起伏全撤
                else if (amp_eff > room)     amp_eff = room;      // 余量不够：按余量收窄
                omega = g_spin_tuning.rate_rad_s +
                        0.5f * amp_eff * (1.0f + phase_sin);
            }
            if (omega > spin_cap)
                omega = spin_cap;    // 减少立即生效：打杆要马上有响应

            // SC8 加速档：自转直接顶到轮速预算上限（平移仍可让路）
            if (supercap::fastGear())
                omega = spin_cap;

            const float spin_floor =
                (g_spin_tuning.rate_rad_s < chassis_def::kSpinMinRadS)
                    ? g_spin_tuning.rate_rad_s
                    : chassis_def::kSpinMinRadS;
            if (g_spin_tuning.wave != chassis_cmd::SpinWave::sine && omega < spin_floor)
                omega = spin_floor;  // 生存底线：宁可让平移被等比缩放

            // 只限加速，避免松手瞬间突跳
            if (omega > g_spin_omega)
            {
                const float step_max = chassis_def::kSpinRateSlewRadS2 * dt_s;
                omega = (omega - g_spin_omega > step_max) ? (g_spin_omega + step_max)
                                                          : omega;
            }
            g_spin_omega   = omega;
            g_spin_cap_dbg = spin_cap;

            twist.vw_rad_s = omega;
        }
        else
        {
            twist = applyYaw(twist, dt_s, yaw_comp, yaw_enabled, yaw_gains, s);
        }

        // 里程计
        {
            std::array<float, 4> cs{};
            for (std::size_t i = 0; i < std::size(wheels); ++i)
                cs[kCornerOfWheel[i]] = snapshot.speed_rad_s[i];
            const auto odo = solver.forward(cs);
            s.odo_x += odo.vx_m_s * dt_s;
            s.odo_y += odo.vy_m_s * dt_s;
        }

        // 位置保持（松杆 + S 档）。参考点取停稳之后的位置，不是松手瞬间的位置。
        if (chassis_cmd::posHold() && sticks_centred &&
            remote.switch_state == chassis_def::kRemoteYawOnSwitch)
        {
            if (s.pos_hold_arm_ms == 0U)
                s.pos_hold_arm_ms = (now_ms == 0U) ? 1U : now_ms;   // 开始计时

            if (!s.pos_hold_active &&
                (now_ms - s.pos_hold_arm_ms) >= chassis_def::kPosHoldSettleMs)
            {
                // 还要确认轮子真的停了，否则会把滑行中的位置当成原点
                bool still = true;
                for (std::size_t i = 0; i < std::size(snapshot.speed_rad_s); ++i)
                {
                    if (std::fabs(snapshot.speed_rad_s[i]) > 0.5f)
                    {
                        still = false;
                        break;
                    }
                }
                if (still)
                {
                    s.pos_hold_active = true;   // 停稳了：此刻的位置才是参考点
                    s.pos_hold_x = s.odo_x;
                    s.pos_hold_y = s.odo_y;
                    log_inf("[poshold] armed at (%.2f, %.2f) m",
                            static_cast<double>(s.pos_hold_x),
                            static_cast<double>(s.pos_hold_y));
                }
            }

            if (!s.pos_hold_active)
            {
                // 停稳窗口内只滑行，不做修正
            }
            else
            {
                const float ex = s.pos_hold_x - s.odo_x;
                const float ey = s.pos_hold_y - s.odo_y;
                const float dist = std::sqrt(ex * ex + ey * ey);
                if (dist > chassis_def::kPosHoldGiveUpM)
                {
                    s.pos_hold_active = false;
                    s.pos_hold_arm_ms = 0U;
                    s.pos_hold_correcting = false;
                    log_wrn("[poshold] released: %.2f m away, gave up",
                            static_cast<double>(dist));
                }
                else
                {
                    // 回差：超过 engage 开始，回到 stop 以内停手
                    if (!s.pos_hold_correcting && dist > chassis_def::kPosHoldEngageM)
                        s.pos_hold_correcting = true;
                    else if (s.pos_hold_correcting && dist < chassis_def::kPosHoldStopM)
                        s.pos_hold_correcting = false;

                    if (s.pos_hold_correcting)
                    {
                        constexpr float kKpXY        = chassis_def::kPosHoldKpXY;
                        constexpr float kMaxHoldMps  = chassis_def::kPosHoldMaxMps;
                        constexpr float kHoldDeadMps = chassis_def::kPosHoldDeadMps;
                        float vxc = ex * kKpXY, vyc = ey * kKpXY;
                        if (vxc >  kMaxHoldMps)  vxc =  kMaxHoldMps;
                        if (vxc < -kMaxHoldMps)  vxc = -kMaxHoldMps;
                        if (vyc >  kMaxHoldMps)  vyc =  kMaxHoldMps;
                        if (vyc < -kMaxHoldMps)  vyc = -kMaxHoldMps;
                        if (vxc <  kHoldDeadMps && vxc > -kHoldDeadMps) vxc = 0.0f;
                        if (vyc <  kHoldDeadMps && vyc > -kHoldDeadMps) vyc = 0.0f;
                        twist.vx_m_s += vxc;
                        twist.vy_m_s += vyc;
                    }
                }
            }
        }
        else
        {
            s.pos_hold_active = false;
            s.pos_hold_arm_ms = 0U;
            s.pos_hold_correcting = false;
        }

        wheel_targets = cornerToWheel(solver.solve(twist));
        drive_all = true;
        return false;
    }

    // ---- Shell Mode::twist --------------------------------------------------
    const chassis_cmd::Request request = chassis_cmd::poll();
    if (request.mode == chassis_cmd::Mode::twist)
    {
        algo::ChassisTwist twist{
            .vx_m_s   = request.values[0],
            .vy_m_s   = request.values[1],
            .vw_rad_s = request.values[2],
        };
        twist = applyYaw(twist, dt_s, yaw_comp, yaw_enabled, yaw_gains, s);
        wheel_targets = cornerToWheel(solver.solve(twist));
        drive_all = true;
        return false;
    }

    // ---- 单轮角度保持 -------------------------------------------------------
    bool no_motion_cmd = true;
    if (drive_all)
    {
        for (std::size_t i = 0; i < std::size(wheels); ++i)
        {
            const float t = wheel_targets[i] < 0.0f ? -wheel_targets[i] : wheel_targets[i];
            if (t > 0.05f) { no_motion_cmd = false; break; }
        }
    }
    if (no_motion_cmd && request.mode == chassis_cmd::Mode::off && chassis_cmd::wheelHold())
    {
        if (!s.wheel_hold_init)
        {
            for (std::size_t i = 0; i < std::size(wheels); ++i)
                s.wheel_hold_angle[i] = snapshot.position_rad[i];
            s.wheel_hold_init = true;
            log_inf("[wheelhold] engaged, holding current angles");
        }
        constexpr float kHoldDeadbandRad = 0.02f;
        constexpr float kCreepRadS       = 3.0f;
        constexpr float kMaxHoldRadS     = 12.0f;

        for (std::size_t i = 0; i < std::size(wheels); ++i)
        {
            float err     = s.wheel_hold_angle[i] - snapshot.position_rad[i];
            const float abs_err = (err < 0.0f) ? -err : err;
            if (abs_err > 6.2832f)
            {
                s.wheel_hold_angle[i] = snapshot.position_rad[i];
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
            float vel = err * 20.0f;
            if (vel >  kMaxHoldRadS) vel =  kMaxHoldRadS;
            if (vel < -kMaxHoldRadS) vel = -kMaxHoldRadS;
            if (vel >= 0.0f && vel <  kCreepRadS) vel =  kCreepRadS;
            else if (vel < 0.0f && vel > -kCreepRadS) vel = -kCreepRadS;
            wheels[i].enable();
            wheels[i].setSpeedRadPerSec(vel);
            wheels[i].updateControl(dt_s);
            snapshot.target_speed_rad_s[i] = vel;
        }
        snapshot.timestamp_ms = now_ms;
        state::write(snapshot);
        motor::DjiM3508Motor::flushGroup(&hfdcan2, chassis_def::kCanTxGroupId);
        return true;
    }
    if (!chassis_cmd::wheelHold())
        s.wheel_hold_init = false;

    // 未处理 → 调用方继续做 speed_rad_s / off 的电机控制
    return false;
}

float spinOmegaDebug()
{
    return g_spin_omega;
}

float spinCapDebug()
{
    return g_spin_cap_dbg;
}

} // namespace chassis_remote
