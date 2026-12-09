// 底盘遥控/键鼠输入处理实现：拨轮分区、子模式切换、键鼠驾驶、
// 位置保持、单轮角度保持、登墙翻转（wall_flip）。

#include "chassis_remote.hpp"
#include "chassis_cmd.hpp"
#include "chassis_def.hpp"
#include "cmd_queue.hpp"
#include "cmsis_os2.h"
#include "dji_m3508.hpp"
#include "fdcan.h"
#include "logging.h"
#include "state.hpp"
#include <cmath>

namespace chassis_remote {

namespace {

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
        motor::DjiM3508Motor::flushBus(&hfdcan2);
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
    motor::DjiM3508Motor::flushBus(&hfdcan2);
    return true;
}

} // anonymous namespace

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

    // ---- wall_flip 优先 -----------------------------------------------------
    if (handleWallFlip(wheels, snapshot, dt_s, now_ms))
        return true;

    // ---- 遥控断线 / 恢复音效 ------------------------------------------------
    const auto remote = state::get<RemoteState>();

    // 航向补偿跟着档位走（每帧比一次，仅状态变化时下发）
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

    // 小星星旋律
    if (s.melody_index < kTwinkleCount)
    {
        if (static_cast<std::int32_t>(now_ms - s.melody_next_ms) >= 0)
        {
            const MelodyNote& note = kTwinkle[s.melody_index++];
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

    // ---- 拨轮分区（带迟滞）+ 按键上升沿 ------------------------------------
    if (remote.online)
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
        s.prev_trigger = (remote.trigger      != 0);
        s.prev_rbtn    = (remote.custom_right  != 0);
        s.prev_lbtn    = (remote.custom_left   != 0);

        if (trig_edge) log_inf("[mode] trigger pressed (zone=%d)", s.dial_zone);
        if (rbtn_edge) log_inf("[mode] right button pressed");
        if (lbtn_edge) log_inf("[mode] left button pressed");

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
    if (s.sub_mode == 2)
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

        const WheelSpeeds kb_targets = cornerToWheel(solver.solve(twist));
        for (std::size_t i = 0; i < std::size(wheels); ++i)
        {
            if (kb_targets[i] > 0.05f || kb_targets[i] < -0.05f)
            {
                s.kb_brake_until = now_ms + 200u;
                break;
            }
        }
        for (std::size_t i = 0; i < std::size(wheels); ++i)
        {
            const float tgt = speedWithDeadband(kb_targets[i]);
            if (tgt == 0.0f)
            {
                if (static_cast<std::int32_t>(s.kb_brake_until - now_ms) > 0)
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
        motor::DjiM3508Motor::flushBus(&hfdcan2);
        return true;
    }

    // ---- GIMBAL 锁死底盘 ----------------------------------------------------
    if (s.sub_mode == 3)
    {
        for (auto& wheel : wheels)
            wheel.disable();
        snapshot.timestamp_ms = now_ms;
        state::write(snapshot);
        motor::DjiM3508Motor::flushBus(&hfdcan2);
        return true;
    }

    // ---- 遥控 S 档 / 其他档位 -----------------------------------------------
    if (remote.online)
    {
        if (remote.switch_state != chassis_def::kChassisSwitch)
        {
            if (s.sub_mode != 0)
            {
                s.sub_mode = 0;
                log_inf("[mode] -> CHASSIS (left S gear)");
            }
            for (auto& wheel : wheels)
                wheel.disable();
            snapshot.timestamp_ms = static_cast<std::uint32_t>(HAL_GetTick());
            state::write(snapshot);
            motor::DjiM3508Motor::flushBus(&hfdcan2);
            if (!s.safe_logged)
            {
                s.safe_logged = true;
                log_wrn("[chassis] switch=%u: chassis locked (only S=%u drives)",
                        static_cast<unsigned>(remote.switch_state),
                        static_cast<unsigned>(chassis_def::kChassisSwitch));
            }
            return true;
        }

        // S 档：解锁底盘
        s.safe_logged = false;
        algo::ChassisTwist twist{
            .vx_m_s   =  remote.ry * chassis_def::kRemoteMaxLinearMps,
            .vy_m_s   = -remote.rx * chassis_def::kRemoteMaxLinearMps,
            .vw_rad_s = -remote.lx * chassis_def::kRemoteMaxYawRadS,
        };

        if (s.sub_mode == 1) // SPIN（小陀螺）
        {
            s.pos_hold_active = false;
            const auto imu_now = state::get<ImuState>();
            const float yaw_now = algo::wrapToPi(
                imu_now.euler_angle.yaw * chassis_def::kYawSign);
            const float cc = std::cos(-yaw_now);
            const float ss = std::sin(-yaw_now);
            const float vxf = twist.vx_m_s, vyf = twist.vy_m_s;
            twist.vx_m_s   = chassis_def::kSpinTranslateScale * (cc * vxf - ss * vyf);
            twist.vy_m_s   = chassis_def::kSpinTranslateScale * (ss * vxf + cc * vyf);
            twist.vw_rad_s = chassis_def::kSpinRateRadS;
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

        // 位置保持（松杆 + S 档）
        const bool sticks_centred = (twist.vx_m_s == 0.0f) &&
                                    (twist.vy_m_s == 0.0f) &&
                                    (twist.vw_rad_s == 0.0f);
        if (sticks_centred && remote.switch_state == chassis_def::kRemoteYawOnSwitch)
        {
            if (!s.pos_hold_active)
            {
                s.pos_hold_active = true;
                s.pos_hold_x = s.odo_x;
                s.pos_hold_y = s.odo_y;
            }
            const float ex = s.pos_hold_x - s.odo_x;
            const float ey = s.pos_hold_y - s.odo_y;
            const float dist = std::sqrt(ex * ex + ey * ey);
            if (dist > 1.5f)
            {
                s.pos_hold_active = false;
                log_wrn("[poshold] released: %.2f m away, gave up",
                        static_cast<double>(dist));
            }
            else if (dist > 0.02f)
            {
                constexpr float kKpXY       = 2.0f;
                constexpr float kMaxHoldMps = 0.30f;
                constexpr float kHoldDeadMps = 0.05f;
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
        else
        {
            s.pos_hold_active = false;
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
        motor::DjiM3508Motor::flushBus(&hfdcan2);
        return true;
    }
    if (!chassis_cmd::wheelHold())
        s.wheel_hold_init = false;

    // 未处理 → 调用方继续做 speed_rad_s / off 的电机控制
    return false;
}

} // namespace chassis_remote
