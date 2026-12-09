// 底盘专属 Shell 命令实现。
// 只处理底盘相关逻辑；系统/硬件命令在 cmds_system.cpp。

#include "cmds_chassis.hpp"
#include "MecanumSolver.hpp"
#include "chassis_cmd.hpp"
#include "chassis_def.hpp"
#include "cmd_queue.hpp"
#include "cmsis_os2.h"
#include "logging.h"
#include "state.hpp"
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
            log_inf("  ESC%u pos=%7.3f rad  tgt=%7.2f  spd=%7.2f rad/s"
                    "  cur=%+6.2f A  temp=%2uC  err=%u",
                    i + 1,
                    static_cast<double>(s.position_rad[i]),
                    static_cast<double>(s.target_speed_rad_s[i]),
                    static_cast<double>(s.speed_rad_s[i]),
                    static_cast<double>(s.current_a[i]),
                    static_cast<unsigned>(s.temperature_c[i]),
                    s.error_code[i]);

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
        if (milliamps < -1000 || milliamps > 1000)
        {
            log_err("[motor] |milliamps| must be <= 1000 for bench testing");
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

    void cmd_speed_limits(int esc, float integral_limit, float max_output)
    {
        if (esc < 0 || esc > 4) { log_err("[speed_limits] esc must be 0..4"); return; }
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
        log_inf("yaw comp %s, holding=%d",
                c.yaw_enabled ? "ON" : "OFF", c.yaw_holding ? 1 : 0);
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

} // namespace shell_chassis
