// 底盘专属 Shell 命令实现。
// 只处理底盘相关逻辑；系统/硬件命令在 cmds_system.cpp。

#include "cmds_chassis.hpp"
#include "MecanumSolver.hpp"
#include "chassis_cmd.hpp"
#include "chassis_def.hpp"
#include "cmd_queue.hpp"
#include "cmsis_os2.h"
#include "fdcan.h"
#include "island.hpp"
#include "logging.h"
#include "main.h"
#include "power_outer.hpp"
#include "state.hpp"
#include "supercap.hpp"
#include <array>
#include <cmath>
#include <cstdio>

namespace shell_chassis
{
    namespace
    {
        void apply_gains(chassis_cmd::Loop loop, const char* tag,
                         int esc, float kp, float ki, float kd)
        {
            if (esc < 0 || esc > 4)
            {
                log_err("[%s] esc must be 0 (all ESCs) or 1..4", tag);
                return;
            }
            if (kp < 0.0f || ki < 0.0f || kd < 0.0f ||
                kp > 100.0f || ki > 100.0f || kd > 100.0f)
            {
                log_err("[%s] gains must be within 0..100", tag);
                return;
            }
            const std::uint8_t wheel = (esc == 0) ? chassis_cmd::kAllWheels
                                                   : static_cast<std::uint8_t>(esc - 1);
            chassis_cmd::setGains(loop, wheel, kp, ki, kd);
            log_inf("[%s] queued for ESC%d: Kp=%.3f Ki=%.3f Kd=%.3f",
                    tag, esc,
                    static_cast<double>(kp),
                    static_cast<double>(ki),
                    static_cast<double>(kd));
        }

        namespace selftest
        {
            int g_pass = 0;
            int g_fail = 0;

            bool near(float value, float expected)
            {
                return std::fabs(value - expected) <=
                       1.0e-3f * (1.0f + std::fabs(expected));
            }

            void check(const char* name,
                       const std::array<float, 4>& got,
                       const std::array<float, 4>& want)
            {
                bool ok = true;
                for (std::size_t i = 0; i < got.size(); ++i)
                    if (!near(got[i], want[i])) ok = false;
                if (ok)
                {
                    ++g_pass;
                    log_inf("[selftest] PASS %s", name);
                }
                else
                {
                    ++g_fail;
                    log_err("[selftest] FAIL %s: got %.4f %.4f %.4f %.4f, "
                            "want %.4f %.4f %.4f %.4f",
                            name,
                            static_cast<double>(got[0]), static_cast<double>(got[1]),
                            static_cast<double>(got[2]), static_cast<double>(got[3]),
                            static_cast<double>(want[0]), static_cast<double>(want[1]),
                            static_cast<double>(want[2]), static_cast<double>(want[3]));
                }
            }
        } // namespace selftest
    } // anonymous namespace

    void cmd_chassis()
    {
        const auto s = state::get<ChassisState>();
        log_inf("chassis online=0x%X timestamp=%u ms estop=%d",
                s.online_mask,
                static_cast<unsigned>(s.timestamp_ms),
                chassis_cmd::isEmergencyStopped() ? 1 : 0);

        if (s.fault_active || s.fault_flags != 0)
            log_wrn("  FAULT flags=0x%02X wheels=0x%X healthy=%u ms %s",
                    s.fault_flags, s.fault_wheels,
                    static_cast<unsigned>(s.fault_healthy_ms),
                    s.fault_active ? "FAULT_SAFE" : "recovering");
        else
            log_inf("  fault: none");

        for (unsigned i = 0; i < 4; ++i)
            log_inf("  ESC%u pos=%7.3f rad tgt=%7.2f spd=%7.2f rad/s"
                    " cur=%+6.2f A temp=%2uC err=%u hz=%u",
                    i + 1,
                    static_cast<double>(s.position_rad[i]),
                    static_cast<double>(s.target_speed_rad_s[i]),
                    static_cast<double>(s.speed_rad_s[i]),
                    static_cast<double>(s.current_a[i]),
                    static_cast<unsigned>(s.temperature_c[i]),
                    s.error_code[i],
                    static_cast<unsigned>(s.feedback_hz[i]));

        // SC0：控制周期实测（DWT）与目标节拍，验收时看这里的 dt/hz
        log_inf("  loop: dt=%.3f ms (%.0f Hz), period=%u ticks",
                static_cast<double>(s.dt_ms),
                static_cast<double>(s.loop_hz),
                static_cast<unsigned>(chassis_def::kPeriodTicks));

        // 松手后的保持行为开关（排障时一眼看出是哪个环在动）
        log_inf("  holds: wheelhold=%d poshold=%d",
                chassis_cmd::wheelHold() ? 1 : 0,
                chassis_cmd::posHold() ? 1 : 0);

        // 小陀螺实时转速 vs 预算上限：打杆时两者会差开（自转给平移让路）
        {
            const auto cs = state::get<ChassisCommandState>();
            const auto sw = chassis_cmd::spin().wave;
            log_inf("  spin: omega=%+.2f rad/s  cap=%.2f rad/s  wave=%s",
                    static_cast<double>(cs.spin_omega),
                    static_cast<double>(cs.spin_cap),
                    (sw == chassis_cmd::SpinWave::constant) ? "const"
                        : (sw == chassis_cmd::SpinWave::sine) ? "sine" : (sw == chassis_cmd::SpinWave::fusion ? "fusion" : "bias"));
        }

        const auto req = chassis_cmd::poll();
        if (req.mode == chassis_cmd::Mode::off)
            log_inf("  bench test: idle");
        else if (req.mode == chassis_cmd::Mode::twist)
            log_inf("  bench test: drive vx=%.3f vy=%.3f wz=%.3f (m/s, m/s, rad/s)",
                    static_cast<double>(req.values[0]),
                    static_cast<double>(req.values[1]),
                    static_cast<double>(req.values[2]));
        else
        {
            const char* unit = (req.mode == chassis_cmd::Mode::current_a)
                                   ? "current A" : "speed rad/s";
            log_inf("  bench test: ESC%u target %.3f %s, continuous",
                    req.wheel + 1, static_cast<double>(req.value), unit);
        }
        log_inf("  loop mode: %s", chassis_cmd::loopModeName());

        const auto c = state::get<ChassisCommandState>();
        log_inf("  cmd: mode=%u wheel=ESC%u target=%.3f estop=%d",
                static_cast<unsigned>(c.mode),
                static_cast<unsigned>(c.wheel + 1),
                static_cast<double>(c.target),
                c.estop ? 1 : 0);
        log_inf("  gains: Kp=%.2f Ki=%.3f Kd=%.3f integral=%.2f max=%.2f A",
                static_cast<double>(c.speed_kp[c.wheel]),
                static_cast<double>(c.speed_ki[c.wheel]),
                static_cast<double>(c.speed_kd[c.wheel]),
                static_cast<double>(c.speed_integral_limit[c.wheel]),
                static_cast<double>(c.speed_max_output[c.wheel]));
    }

    void cmd_motor(int esc, int milliamps)
    {
        if (esc < 1 || esc > 4) { log_err("[motor] esc must be 1..4"); return; }
        if (milliamps < -10000 || milliamps > 10000)
        {
            // 台架用：SC5 堵转实验需要 2~8 A 才能把功率信号拉到可测范围
            // （1 A 时四轮合计只有约 0.3 W，低于超电 1 W 的量化精度）。
            // C620 额定 20 A，10 A 上限对短时台架试验是安全的。
            log_err("[motor] |milliamps| must be <= 10000 for bench testing");
            return;
        }
        if (chassis_cmd::isEmergencyStopped())
        {
            log_err("[motor] emergency stop active; send resume first");
            return;
        }
        chassis_cmd::armContinuousCurrent(
            static_cast<std::uint8_t>(esc - 1),
            static_cast<float>(milliamps) * 0.001f);
        log_inf("[motor] ESC%d current %d mA, continuous; motor_stop to stop",
                esc, milliamps);
    }

    void cmd_motor_vel(int esc, int millirad)
    {
        if (esc < 1 || esc > 4) { log_err("[motor_vel] esc must be 1..4"); return; }
        if (millirad < -60000 || millirad > 60000)
        {
            log_err("[motor_vel] |millirad/s| must be <= 60000");
            return;
        }
        if (chassis_cmd::isEmergencyStopped())
        {
            log_err("[motor_vel] emergency stop active; send resume first");
            return;
        }
        chassis_cmd::armContinuousSpeed(
            static_cast<std::uint8_t>(esc - 1),
            static_cast<float>(millirad) * 0.001f);
        log_inf("[motor_vel] ESC%d speed %d millirad/s; use stop to halt", esc, millirad);
    }

    void cmd_bmotor(int esc, int milliamps)
    {
        if (esc < 1 || esc > 4) { log_err("[bmotor] esc must be 1..4"); return; }
        if (milliamps < 0 || milliamps > 1000)
        {
            log_err("[bmotor] current must be 0..1000 mA");
            return;
        }
        if (chassis_cmd::isEmergencyStopped())
        {
            log_err("[bmotor] emergency stop active; send resume first");
            return;
        }
        chassis_cmd::armContinuousCurrent(
            static_cast<std::uint8_t>(esc - 1),
            -static_cast<float>(milliamps) * 0.001f);
        log_inf("[bmotor] ESC%d reverse %d mA; use stop to halt", esc, milliamps);
    }

    void cmd_bmotor_vel(int esc, int millirad)
    {
        if (esc < 1 || esc > 4) { log_err("[bmotor_vel] esc must be 1..4"); return; }
        if (millirad < 0 || millirad > 60000)
        {
            log_err("[bmotor_vel] speed must be 0..60000 mrad/s");
            return;
        }
        if (chassis_cmd::isEmergencyStopped())
        {
            log_err("[bmotor_vel] emergency stop active; send resume first");
            return;
        }
        chassis_cmd::armContinuousSpeed(
            static_cast<std::uint8_t>(esc - 1),
            -static_cast<float>(millirad) * 0.001f);
        log_inf("[bmotor_vel] ESC%d reverse %d millirad/s; use stop to halt",
                esc, millirad);
    }

    void cmd_motor_stop()
    {
        chassis_cmd::release();
        log_inf("[motor] request released; all wheels go to zero on the next cycle");
    }

    void cmd_stop()
    {
        chassis_cmd::emergencyStop();
        log_wrn("[stop] EMERGENCY STOP latched; send resume to clear.");
    }

    void cmd_estop()
    {
        chassis_cmd::emergencyStop();
        log_wrn("[estop] latched: sequence cancelled, all wheels disabled");
    }

    void cmd_resume()
    {
        chassis_cmd::clearEmergencyStop();
        log_inf("[resume] emergency stop cleared; use motor/motor_vel to drive again");
    }

    // 台架模式：遥控在线时也让 bench 命令生效（SC5 堵转/空转实验用）
    void cmd_bench(std::string_view mode)    {
        if (mode == "on")
        {
            chassis_cmd::setBenchOverride(true);
            log_wrn("[bench] ON: remote ignored, motor/motor_vel commands take effect");
        }
        else if (mode == "off")
        {
            chassis_cmd::setBenchOverride(false);
            log_inf("[bench] OFF: remote control restored");
        }
        else
        {
            log_err("[bench] usage: bench on | off");
        }
    }

    // ---- SC5 慢速外环 -------------------------------------------------------
    void cmd_pwr_outer(std::string_view mode)
    {
        if (mode == "on")
        {
            power_outer::setEnabled(true);
            log_inf("[outer] ON: slow PI trims P_target by measured cap power (limit +-15 W)");
        }
        else if (mode == "off")
        {
            power_outer::setEnabled(false);
            log_inf("[outer] OFF: pure model feed-forward");
        }
        else
        {
            log_err("[outer] usage: outer on | off");
            return;
        }
        const auto d = power_outer::diag();
        log_inf("[outer] trim=%.2f W  err=%.2f W  filtered=%.1f W  kp=%.3f ki=%.4f",
                static_cast<double>(d.trim_w), static_cast<double>(d.error_w),
                static_cast<double>(d.filtered_w),
                static_cast<double>(power_outer::kp()),
                static_cast<double>(power_outer::ki()));
    }

    void cmd_pwr_outer_gain(float kp, float ki)
    {
        power_outer::setGains(kp, ki);
        log_inf("[outer] gains kp=%.3f ki=%.4f",
                static_cast<double>(power_outer::kp()),
                static_cast<double>(power_outer::ki()));
    }

    void cmd_pwr_outer_stat()
    {
        const auto d = power_outer::diag();
        log_inf("[outer] %s  trim=%+.2f W  err=%+.2f W  filtered=%.1f W  valid=%u",
                power_outer::enabled() ? "ON" : "OFF",
                static_cast<double>(d.trim_w), static_cast<double>(d.error_w),
                static_cast<double>(d.filtered_w), d.valid ? 1U : 0U);
    }

    // SC6：裁判功率上限同步开关 + 状态查询
    void cmd_cap_ref(std::string_view mode)
    {
        if (mode == "on")
        {
            chassis_cmd::setRefLimitEnabled(true);
            log_inf("[cap_ref] ON: DATA[2] = min(referee, %u W), only lowers",
                    static_cast<unsigned>(chassis_def::kTeamChassisLimitW));
        }
        else if (mode == "off")
        {
            chassis_cmd::setRefLimitEnabled(false);
            log_inf("[cap_ref] OFF: DATA[2] follows cap_set only");
        }
        else
        {
            log_err("[cap_ref] usage: cap_ref on | off   (status: cap_ref_stat)");
        }
    }

    void cmd_cap_ref_stat()
    {
        const auto ref = state::get<RefereeState>();
        const std::uint16_t sim = chassis_cmd::refSimW();
        log_inf("[cap_ref] %s  referee=%s limit=%u W  sim=%u W  team_cap=%u W  DATA[2]=%u W",
                chassis_cmd::refLimitEnabled() ? "ON" : "OFF",
                ref.online ? "online" : "offline",
                static_cast<unsigned>(ref.chassis_power_limit_w),
                static_cast<unsigned>(sim),
                static_cast<unsigned>(chassis_def::kTeamChassisLimitW),
                static_cast<unsigned>(supercap::powerLimit()));
    }

    // SC6 压测 (e)：模拟裁判上限跳变。ref_sim <W>，ref_sim 0 关闭
    void cmd_ref_sim(int watts)
    {
        if (watts < 0 || watts > 255)
        {
            log_err("[ref_sim] usage: ref_sim <0..255>  (0 = off)");
            return;
        }
        chassis_cmd::setRefSimW(static_cast<std::uint16_t>(watts));
        if (watts == 0)
            log_inf("[ref_sim] OFF: back to real referee limit");
        else
            log_inf("[ref_sim] simulating referee limit %d W (clamped to team cap)",
                    watts);
    }

    void cmd_speed_limits(int esc, float integral_limit, float max_output)
    {        if (esc < 0 || esc > 4) { log_err("[speed_limits] esc must be 0..4"); return; }
        if (integral_limit < 0.0f || integral_limit > 100.0f)
        {
            log_err("[speed_limits] integral_limit must be 0..100");
            return;
        }
        if (max_output < 0.0f || max_output > 20.0f)
        {
            log_err("[speed_limits] max_output must be 0..20 A");
            return;
        }
        const std::uint8_t wheel = (esc == 0) ? chassis_cmd::kAllWheels
                                              : static_cast<std::uint8_t>(esc - 1);
        chassis_cmd::setLimits(wheel, integral_limit, max_output);
        log_inf("[speed_limits] ESC%d: integral=%.2f max_output=%.2f A",
                esc,
                static_cast<double>(integral_limit),
                static_cast<double>(max_output));
    }

    void cmd_pid(int esc, float kp, float ki, float kd)
    {
        apply_gains(chassis_cmd::Loop::speed, "pid", esc, kp, ki, kd);
    }

    void cmd_speed_pid(int esc, float kp, float ki, float kd)
    {
        apply_gains(chassis_cmd::Loop::speed, "speed_pid", esc, kp, ki, kd);
    }

    void cmd_current_pid(int esc, float kp, float ki, float kd)
    {
        apply_gains(chassis_cmd::Loop::current, "current_pid", esc, kp, ki, kd);
    }

    void cmd_cascade(std::string_view outer, std::string_view inner)
    {
        std::uint8_t mode = 0xFF;
        const char* desc = "";
        if (outer == "speed" && inner == "current") { mode = 2; desc = "speed -> current"; }
        else if (outer == "speed" && inner == "speed") { mode = 0; desc = "speed only"; }

        if (mode == 0xFF)
        {
            log_err("[cascade] use: cascade speed current | cascade speed speed");
            return;
        }
        chassis_cmd::setLoopMode(mode);
        log_inf("[cascade] %s (mode %u)", desc, static_cast<unsigned>(mode));
    }

    void cmd_drive(int vx_mm, int vy_mm, int wz_mrad)
    {
        if (vx_mm < -5000 || vx_mm > 5000 || vy_mm < -5000 || vy_mm > 5000)
        {
            log_err("[drive] vx and vy must be within +-5000 mm/s");
            return;
        }
        if (wz_mrad < -10000 || wz_mrad > 10000)
        {
            log_err("[drive] wz must be within +-10000 mrad/s");
            return;
        }
        if (chassis_cmd::isEmergencyStopped())
        {
            log_err("[drive] emergency stop active; send resume first");
            return;
        }
        chassis_cmd::armContinuousTwist(
            static_cast<float>(vx_mm) * 0.001f,
            static_cast<float>(vy_mm) * 0.001f,
            static_cast<float>(wz_mrad) * 0.001f);
        log_inf("[drive] vx=%d mm/s vy=%d mm/s wz=%d mrad/s; motor_stop to halt",
                vx_mm, vy_mm, wz_mrad);
    }

    void cmd_selftest()
    {
        using algo::ChassisTwist;

        algo::MecanumGeometry geom{};
        geom.wheel_radius_m   = chassis_def::kWheelRadiusM;
        geom.half_wheelbase_m = chassis_def::kHalfWheelbaseM;
        geom.half_track_m     = chassis_def::kHalfTrackM;
        geom.max_wheel_rad_s  = chassis_def::kMaxWheelRadS;
        for (float& s : geom.wheel_sign)
            s = 1.0f;

        const algo::MecanumSolver solver(geom);
        if (!solver.valid())
        {
            log_err("[selftest] invalid geometry");
            return;
        }

        selftest::g_pass = 0;
        selftest::g_fail = 0;

        const float r   = geom.wheel_radius_m;
        const float arm = geom.half_wheelbase_m + geom.half_track_m;

        { const float v = 0.5f / r;
          selftest::check("forward vx=0.5",
              solver.solve(ChassisTwist{.vx_m_s=0.5f}), {v, v, v, v}); }

        { const float v = 0.5f / r;
          selftest::check("strafe vy=0.5",
              solver.solve(ChassisTwist{.vy_m_s=0.5f}), {-v, v, v, -v}); }

        { const float v = arm / r;
          selftest::check("spin vw=1",
              solver.solve(ChassisTwist{.vw_rad_s=1.0f}), {-v, v, -v, v}); }

        { const float fl = (0.3f - 0.4f) / r, fr = (0.3f + 0.4f) / r;
          selftest::check("diagonal vx=0.3 vy=0.4",
              solver.solve(ChassisTwist{.vx_m_s=0.3f, .vy_m_s=0.4f}),
              {fl, fr, fr, fl}); }

        { const auto out = solver.solve(ChassisTwist{.vx_m_s=100.0f});
          selftest::check("saturate vx=100", out,
              {geom.max_wheel_rad_s, geom.max_wheel_rad_s,
               geom.max_wheel_rad_s, geom.max_wheel_rad_s}); }

        { const ChassisTwist cmd{.vx_m_s=0.35f, .vy_m_s=-0.20f, .vw_rad_s=0.80f};
          const auto wheels = solver.solve(cmd);
          const ChassisTwist back = solver.forward(wheels);
          if (selftest::near(back.vx_m_s, cmd.vx_m_s) &&
              selftest::near(back.vy_m_s, cmd.vy_m_s) &&
              selftest::near(back.vw_rad_s, cmd.vw_rad_s))
          { ++selftest::g_pass; log_inf("[selftest] PASS solve->forward round trip"); }
          else
          { ++selftest::g_fail;
            log_err("[selftest] FAIL round trip: got vx=%.4f vy=%.4f vw=%.4f",
                    static_cast<double>(back.vx_m_s), static_cast<double>(back.vy_m_s),
                    static_cast<double>(back.vw_rad_s)); } }

        log_inf("[selftest] %d passed, %d failed (r=%.4f m, arm=%.4f m, max=%.1f rad/s)",
                selftest::g_pass, selftest::g_fail,
                static_cast<double>(r), static_cast<double>(arm),
                static_cast<double>(geom.max_wheel_rad_s));
    }

    void cmd_yaw()
    {
        const auto c = state::get<ChassisCommandState>();
        const auto t = chassis_cmd::yaw();
        log_inf("yaw comp %s, holding=%d, follow_switch=%d",
                c.yaw_enabled ? "ON" : "OFF", c.yaw_holding ? 1 : 0,
                chassis_cmd::yawFollow() ? 1 : 0);
        log_inf("  target=%+.4f rad  current=%+.4f rad  error=%+.4f rad",
                static_cast<double>(c.yaw_target),
                static_cast<double>(c.yaw_current),
                static_cast<double>(c.yaw_error));
        log_inf("  comp=%+.3f rad/s  Kp=%.3f Kd=%.3f max=%.2f deadband=%.2f rad/s",
                static_cast<double>(c.yaw_comp),
                static_cast<double>(t.kp), static_cast<double>(t.kd),
                static_cast<double>(t.max_comp_rad_s),
                static_cast<double>(t.cmd_deadband_rad_s));
    }

    void cmd_yaw_switch(std::string_view arg)
    {
        auto t = chassis_cmd::yaw();
        if      (arg == "on")  t.enable = true;
        else if (arg == "off") t.enable = false;
        else
        {
            log_err("[yaw] use: yaw on | off");
            return;
        }
        chassis_cmd::setYaw(t);
        log_inf("[yaw] %s requested", t.enable ? "ON" : "OFF");
    }

    void cmd_yaw_pid(float kp, float kd)
    {
        if (kp < 0.0f || kp > 100.0f || kd < 0.0f || kd > 100.0f)
        {
            log_err("[yaw_pid] gains must be within 0..100");
            return;
        }
        auto t  = chassis_cmd::yaw();
        t.kp = kp;
        t.kd = kd;
        chassis_cmd::setYaw(t);
        log_inf("[yaw_pid] Kp=%.3f Kd=%.3f",
                static_cast<double>(kp), static_cast<double>(kd));
    }

    void cmd_yaw_limit(float max_comp, float deadband)
    {
        if (max_comp < 0.0f || max_comp > 10.0f)
        {
            log_err("[yaw_limit] max comp must be 0..10 rad/s");
            return;
        }
        if (deadband < 0.0f || deadband > 5.0f)
        {
            log_err("[yaw_limit] deadband must be 0..5 rad/s");
            return;
        }
        auto t = chassis_cmd::yaw();
        t.max_comp_rad_s      = max_comp;
        t.cmd_deadband_rad_s  = deadband;
        chassis_cmd::setYaw(t);
        log_inf("[yaw_limit] max=%.2f rad/s, deadband=%.2f rad/s",
                static_cast<double>(max_comp), static_cast<double>(deadband));
    }

    void cmd_onwall(float deg, float time_s)
    {
        if (deg == 0.0f || deg > 720.0f || deg < -720.0f)
        {
            log_err("[onwall] angle must be non-zero and within +-720 deg");
            return;
        }
        if (time_s < 0.05f || time_s > 5.0f)
        {
            log_err("[onwall] time must be within 0.05..5.0 s");
            return;
        }
        const float rad = deg * 0.0174532925f;
        chassis_cmd::arm(0, rad, chassis_cmd::Mode::wall_flip, 20000);
        log_inf("[onwall] ESC1 rotate %+.1f deg (%.3f rad), nominal %.2f s",
                static_cast<double>(deg), static_cast<double>(rad),
                static_cast<double>(time_s));
    }

    void cmd_wheelhold(std::string_view arg)
    {
        if      (arg == "on")  { chassis_cmd::setWheelHold(true);  log_inf("[wheelhold] ON"); }
        else if (arg == "off") { chassis_cmd::setWheelHold(false); log_inf("[wheelhold] OFF"); }
        else log_err("[wheelhold] use: wheelhold on | off");
    }

    void cmd_poshold(std::string_view arg)
    {
        if      (arg == "on")  { chassis_cmd::setPosHold(true);  log_inf("[poshold] ON (return to the hold point)"); }
        else if (arg == "off") { chassis_cmd::setPosHold(false); log_inf("[poshold] OFF (no return)"); }
        else log_err("[poshold] use: poshold on | off");
    }

    void cmd_yaw_follow(std::string_view arg)
    {
        if (arg == "on")
        {
            chassis_cmd::setYawFollow(true);
            log_inf("[yaw_follow] ON (heading hold follows the S switch)");
        }
        else if (arg == "off")
        {
            chassis_cmd::setYawFollow(false);
            log_inf("[yaw_follow] OFF (use yaw_switch manually)");
        }
        else
        {
            log_err("[yaw_follow] use: yaw_follow on | off");
        }
    }

    namespace spin_util
    {
        constexpr const char* waveName(chassis_cmd::SpinWave w)
        {
            switch (w)
            {
            case chassis_cmd::SpinWave::constant: return "const";
            case chassis_cmd::SpinWave::sine:     return "sine";
            case chassis_cmd::SpinWave::fusion:   return "fusion";
            default:                              return "bias";
            }
        }

        // 纯自转时轮速 = (半轴距 + 半轮距) / 轮半径 × Ω
        float peakWheelRadS(float omega)
        {
            const float k = (chassis_def::kHalfWheelbaseM + chassis_def::kHalfTrackM) /
                            chassis_def::kWheelRadiusM;
            return k * omega;
        }
    } // namespace spin_util

    void cmd_spin()
    {
        const auto t = chassis_cmd::spin();

        // 各波形的最小/最大自转角速度
        float min_w = t.rate_rad_s;
        float max_w = t.rate_rad_s;
        if (t.wave == chassis_cmd::SpinWave::sine)
        {
            min_w = 0.0f;
            max_w = t.amp_rad_s;
        }
        else if (t.wave == chassis_cmd::SpinWave::bias || t.wave == chassis_cmd::SpinWave::fusion)
        {
            min_w = t.rate_rad_s;
            max_w = t.rate_rad_s + t.amp_rad_s;
        }

        const float max_wheel = spin_util::peakWheelRadS(max_w);
        const float min_wheel = spin_util::peakWheelRadS(min_w);
        const bool  over      = max_wheel > chassis_def::kMaxWheelRadS;

        if (t.wave == chassis_cmd::SpinWave::fusion)
            log_inf("spin: wave=fusion rate=%.2f amp=%.2f rad/s scale=%.2fx",
                    static_cast<double>(t.rate_rad_s), static_cast<double>(t.amp_rad_s),
                    static_cast<double>(t.fusion_scale));
        else
            log_inf("spin: wave=%s  rate=%.2f  amp=%.2f rad/s  freq=%.2f Hz",
                spin_util::waveName(t.wave),
                static_cast<double>(t.rate_rad_s),
                static_cast<double>(t.amp_rad_s),
                static_cast<double>(t.freq_hz));
        log_inf("  omega=%.2f..%.2f rad/s -> wheel %.1f..%.1f (max %.0f, peak %u%%)%s",
                static_cast<double>(min_w), static_cast<double>(max_w),
                static_cast<double>(min_wheel), static_cast<double>(max_wheel),
                static_cast<double>(chassis_def::kMaxWheelRadS),
                static_cast<unsigned>(100.0f * max_wheel / chassis_def::kMaxWheelRadS),
                over ? "  ← 超限，逆解会等比缩放" : "");

        switch (t.wave)
        {
        case chassis_cmd::SpinWave::sine:
            log_inf("  sine: omega crosses zero every cycle -> brief stop window");
            break;
        case chassis_cmd::SpinWave::fusion:
            log_inf("  fusion: weights 8/5/2, period %.2f s", 62.831853 / t.fusion_scale);
            break;
        case chassis_cmd::SpinWave::bias:
            log_inf("  bias: floor=rate, no slow trough (min %.1f rad/s)",
                    static_cast<double>(t.rate_rad_s));
            break;
        default:
            log_inf("  const: %.2f rad/s", static_cast<double>(t.rate_rad_s));
            break;
        }

        // 平移让路规则：先收窄起伏，再降速，但守 4.5 rad/s 的生存下限
        const float kArm = (chassis_def::kHalfWheelbaseM + chassis_def::kHalfTrackM) /
                           chassis_def::kWheelRadiusM;
        const float budget = chassis_def::kMaxWheelRadS * chassis_def::kSpinWheelBudgetRatio;
        const float cap_full_stick =
            (budget - chassis_def::kRemoteMaxLinearMps / chassis_def::kWheelRadiusM) / kArm;
        const float needed_full_stick =
            chassis_def::kSpinMinRadS * kArm +
            chassis_def::kRemoteMaxLinearMps / chassis_def::kWheelRadiusM;
        const float scale_full_stick =
            (needed_full_stick > budget) ? (budget / needed_full_stick) : 1.0f;
        log_inf("  translate: shrink ripple first, then slow down; floor %.1f rad/s"
                "（满杆平移时预算上限 %.2f rad/s，被下限兜住→整体缩放 %u%%）",
                static_cast<double>(chassis_def::kSpinMinRadS),
                static_cast<double>(cap_full_stick),
                static_cast<unsigned>(100.0f * scale_full_stick));
    }

    void cmd_spin_wave(std::string_view arg)
    {
        auto t = chassis_cmd::spin();
        if      (arg == "const") t.wave = chassis_cmd::SpinWave::constant;
        else if (arg == "sine")  t.wave = chassis_cmd::SpinWave::sine;
        else if (arg == "fusion") t.wave = chassis_cmd::SpinWave::fusion;
        else if (arg == "bias")  t.wave = chassis_cmd::SpinWave::bias;
        else
        {
            log_err("[spin_wave] use: spin_wave const | sine | bias | fusion");
            return;
        }
        chassis_cmd::setSpin(t);
        log_inf("[spin_wave] %s", spin_util::waveName(t.wave));
    }

    void cmd_spin_rate(float rad_s)
    {
        if (!(rad_s >= 0.0f && rad_s <= 7.0f))
        {
            log_err("[spin_rate] rate must be within 0..7 rad/s");
            return;
        }
        auto t = chassis_cmd::spin();
        t.rate_rad_s = rad_s;
        chassis_cmd::setSpin(t);
        const float peak = spin_util::peakWheelRadS(rad_s + t.amp_rad_s);
        log_inf("[spin_rate] floor %.2f rad/s, peak wheel %.1f rad/s (%u%%)%s",
                static_cast<double>(rad_s),
                static_cast<double>(peak),
                static_cast<unsigned>(100.0f * peak / chassis_def::kMaxWheelRadS),
                (peak > chassis_def::kMaxWheelRadS) ? " ← 超限会等比缩放" : "");
    }

    void cmd_spin_fusion(float amp, float scale)
    {
        if (!(amp >= 0.0f && amp <= 4.0f && scale >= 0.1f && scale <= 5.0f))
        {
            log_err("[spin_fusion] amp 0..4 rad/s, scale 0.1..5");
            return;
        }
        auto t = chassis_cmd::spin();
        t.amp_rad_s = amp;
        t.fusion_scale = scale;
        chassis_cmd::setSpin(t);
        log_inf("[spin_fusion] amp=%.2f rad/s scale=%.2fx",
                static_cast<double>(amp), static_cast<double>(scale));
    }

    void cmd_spin_sine(float amp, float freq)
    {
        if (!(amp >= 0.0f && amp <= 4.0f))
        {
            log_err("[spin_sine] amp must be within 0..4 rad/s");
            return;
        }
        if (!(freq >= 0.05f && freq <= 3.0f))
        {
            log_err("[spin_sine] freq must be within 0.05..3 Hz");
            return;
        }
        auto t = chassis_cmd::spin();
        t.amp_rad_s = amp;
        t.freq_hz   = freq;
        chassis_cmd::setSpin(t);
        log_inf("[spin_sine] amp=%.2f rad/s freq=%.2f Hz (peak wheel %.1f rad/s)",
                static_cast<double>(amp), static_cast<double>(freq),
                static_cast<double>(spin_util::peakWheelRadS(t.rate_rad_s + amp)));
    }

    // ---------------------------------------------------------------- 超电（SC2）
    void cmd_cap()
    {
        const auto s = state::get<SuperCapState>();
        const auto age_ms = s.last_rx_ms == 0U ? 0U : HAL_GetTick() - s.last_rx_ms;
        log_inf("cap %s  available=%d  status=0x%02X  energy=%u%%",
                s.online ? "ONLINE" : "OFFLINE", s.available ? 1 : 0,
                static_cast<unsigned>(s.status_code), static_cast<unsigned>(s.energy_pct));
        log_inf("  motor_power=%u W  vbat=%.1f V  chassis_power=%u W",
                static_cast<unsigned>(s.motor_power_w),
                static_cast<double>(s.vbat_v),
                static_cast<unsigned>(s.chassis_power_w));
        log_inf("  rx=%lu  tx=%lu  age=%lu ms  cmd: en=%u limit=%u W",
                static_cast<unsigned long>(s.rx_count),
                static_cast<unsigned long>(s.tx_count),
                static_cast<unsigned long>(age_ms),
                static_cast<unsigned>(s.tx_enable),
                static_cast<unsigned>(s.tx_power_limit_w));
        log_inf("  link: max_gap=%lu ms  losses=%lu (gap>200ms since boot)",
                static_cast<unsigned long>(s.max_gap_ms),
                static_cast<unsigned long>(s.loss_count));
        log_inf("  raw: %02X %02X %02X %02X %02X %02X %02X %02X",
                s.raw[0], s.raw[1], s.raw[2], s.raw[3],
                s.raw[4], s.raw[5], s.raw[6], s.raw[7]);
        log_inf("  alarm: %s (beep every 2 s while offline)",
                supercap::alarmEnabled() ? "ON" : "OFF");
        if (s.tx_enable == 0)
            log_inf("  supercap disabled: boost inhibited");
    }

    void cmd_cap_set(int en, int limit_w)
    {
        if (en != 0 && en != 1)
        {
            log_err("[cap_set] use: cap_set <en 0|1> <limit_w>");
            return;
        }
        if (limit_w < 0 || limit_w > 255)
        {
            log_err("[cap_set] limit must be within 0..255 W");
            return;
        }
        supercap::setCommand(en == 1, static_cast<std::uint8_t>(limit_w));
        log_inf("[cap_set] enable=%d DATA[2]=%d W  (this is the referee limit sent to cap, NOT P_target)",
                en, limit_w);
    }

    void cmd_cap_power(float watts)
    {
        // P_target 手动值。与 DATA[2] 完全分离。
        // 注意：现在默认是自动模式（P_target = DATA[2] + 加速量），
        // 发这条命令会自动切到手动模式；要回自动模式用 cap_auto on。
        if (watts < 0.0f || watts > 500.0f)
        {
            log_err("[cap_power] range: 0..500 W  (typical: 40..150 W)");
            return;
        }
        supercap::setAuto(false);
        supercap::setPTarget(watts);
        log_inf("[cap_power] MANUAL mode: P_target = %.1f W  (DATA[2] stays at %u W)",
                static_cast<double>(watts),
                static_cast<unsigned>(supercap::powerLimit()));
    }

    // 自动模式：P_target = DATA[2] + 加速量（受能量门限约束）
    void cmd_cap_auto(std::string_view arg)
    {
        if (arg == "on")
        {
            supercap::setAuto(true);
            log_inf("[cap_auto] ON: P_target = DATA[2] + boost = %.1f + %.1f = %.1f W",
                    static_cast<double>(supercap::powerLimit()),
                    static_cast<double>(supercap::effectiveBoostW()),
                    static_cast<double>(supercap::effectivePTarget()));
        }
        else if (arg == "off")
        {
            supercap::setAuto(false);
            log_inf("[cap_auto] OFF: manual P_target = %.1f W",
                    static_cast<double>(supercap::pTarget()));
        }
        else
        {
            log_err("[cap_auto] usage: cap_auto on | off");
        }
    }

    // 加速档开关（也可以按遥控的暂停键切换）
    void cmd_cap_gear(std::string_view arg)
    {
        if (arg == "on" || arg == "off")
        {
            const bool fast = (arg == "on");
            supercap::applyGearPreset(fast);
            log_inf("[cap_gear] gear=%s  mode=%s  boost=%.0f W  effective=%.0f W  P_target=%.0f W  outer=%s",
                    fast ? "FAST" : "NORMAL",
                    supercap::autoEnabled() ? "auto" : "MANUAL",
                    static_cast<double>(supercap::boostW()),
                    static_cast<double>(supercap::effectiveBoostW()),
                    static_cast<double>(supercap::effectivePTarget()),
                    power_outer::enabled() ? "ON" : "OFF");
        }
        else
        {
            log_err("[cap_gear] usage: cap_gear on | off");
        }
    }

    // 加速量（W）
    void cmd_cap_boost(float watts)
    {
        if (watts < 0.0f || watts > 300.0f)
        {
            log_err("[cap_boost] range: 0..300 W  (typical 20..60 W)");
            return;
        }
        supercap::setBoostW(watts);
        log_inf("[cap_boost] boost = %.0f W  (effective now %.0f W, P_target %.0f W)",
                static_cast<double>(watts),
                static_cast<double>(supercap::effectiveBoostW()),
                static_cast<double>(supercap::effectivePTarget()));
    }

    // SC6 压测排障：一行打印超电状态 + 安全层输入（只读，不改任何门限）。
    void cmd_cap_diag()
    {
        const auto s = state::get<SuperCapState>();
        const auto ref = state::get<RefereeState>();
        const auto age_ms = s.last_rx_ms == 0U ? 0U : HAL_GetTick() - s.last_rx_ms;
        log_inf("cap_diag online=%d avail=%d hold=%d status=0x%02X energy=%u%% "
                "boost_en=%d boost_eff=%.1f P_target=%.1f DATA[2]=%u "
                "ref_online=%d ref_limit=%u buf=%uJ age=%lu ms raw=%02X %02X %02X %02X %02X %02X %02X %02X",
                s.online ? 1 : 0, s.available ? 1 : 0, s.energy_hold ? 1 : 0,
                static_cast<unsigned>(s.status_code), static_cast<unsigned>(s.energy_pct),
                supercap::boostEnabled() ? 1 : 0,
                static_cast<double>(supercap::effectiveBoostW()),
                static_cast<double>(supercap::effectivePTarget()),
                static_cast<unsigned>(supercap::powerLimit()),
                ref.online ? 1 : 0,
                static_cast<unsigned>(ref.chassis_power_limit_w),
                static_cast<unsigned>(ref.buffer_energy_j),
                static_cast<unsigned long>(age_ms),
                s.raw[0], s.raw[1], s.raw[2], s.raw[3], s.raw[4], s.raw[5], s.raw[6], s.raw[7]);
    }

    void cmd_cap_power_status()
    {
        const auto pls = state::get<PowerLimitState>();
        const auto age = static_cast<std::uint32_t>(HAL_GetTick()) - pls.timestamp_ms;
        log_inf("[cap_power] P_target=%.1f W  initial=%.1f W  limited=%.1f W  "
                "scale=%.3f  limited=%s  age=%lu ms",
                static_cast<double>(pls.p_target_w),
                static_cast<double>(pls.p_pred_initial_w),
                static_cast<double>(pls.p_pred_limited_w),
                static_cast<double>(pls.scale_factor),
                pls.was_limited ? "YES" : "no",
                static_cast<unsigned long>(age));
        log_inf("  mode=%s  gear=%s  ref(DATA[2])=%.0f W  boost_eff=%.0f W  energy=%.0f%%",
                supercap::autoEnabled() ? "auto" : "MANUAL",
                supercap::fastGear() ? "FAST" : "NORMAL",
                static_cast<double>(pls.p_ref_w),
                static_cast<double>(pls.boost_eff_w),
                static_cast<double>(pls.energy_pct));
        log_inf("  cmd_raw:     %+6.0f %+6.0f %+6.0f %+6.0f",
                static_cast<double>(pls.cmd_raw[0]), static_cast<double>(pls.cmd_raw[1]),
                static_cast<double>(pls.cmd_raw[2]), static_cast<double>(pls.cmd_raw[3]));
        log_inf("  limited_raw: %+6.0f %+6.0f %+6.0f %+6.0f",
                static_cast<double>(pls.limited_raw[0]), static_cast<double>(pls.limited_raw[1]),
                static_cast<double>(pls.limited_raw[2]), static_cast<double>(pls.limited_raw[3]));
    }

    void cmd_cap_alarm(std::string_view arg)
    {
        if (arg == "on")
        {
            supercap::setAlarm(true);
            log_inf("[cap_alarm] ON (beep every 2 s while offline)");
        }
        else if (arg == "off")
        {
            supercap::setAlarm(false);
            log_inf("[cap_alarm] OFF (no beep)");
        }
        else
        {
            log_err("[cap_alarm] use: cap_alarm on | off");
        }
    }

    void cmd_buzzer(std::string_view arg)
    {
        if (arg == "on")
        {
            chassis_cmd::setAlarmSound(true);
            log_inf("[buzzer] ON (fault and supercap alarms beep)");
        }
        else if (arg == "off")
        {
            chassis_cmd::setAlarmSound(false);
            log_inf("[buzzer] OFF (silent; protection still active)");
        }
        else
        {
            log_err("[buzzer] use: buzzer on | off");
        }
    }

    void cmd_buzz()
    {
        const auto queued = (buzzerQueueHandle != nullptr)
                                ? osMessageQueueGetCount(buzzerQueueHandle)
                                : 0U;
        log_inf("buzz: sound=%s cap_alarm=%s queue=%lu pushes=%lu last=%s",
                chassis_cmd::alarmSound() ? "ON" : "OFF",
                supercap::alarmEnabled() ? "ON" : "OFF",
                static_cast<unsigned long>(queued),
                static_cast<unsigned long>(chassis_cmd::alarmPushCount()),
                chassis_cmd::alarmSourceName(chassis_cmd::lastAlarmSource()));
    }

    void cmd_island()
    {
        island::printStatus();
    }

} // namespace shell_chassis
