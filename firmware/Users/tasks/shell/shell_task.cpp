#include "shell_task.hpp"

#include "MecanumSolver.hpp"
#include "chassis_cmd.hpp"
#include "chassis_def.hpp"
#include "cmd_queue.hpp"
#include "cmsis_os2.h"
#include "fdcan.h"
#include "flash.hpp"
#include "kvdb_service.h"
#include "logging.h"
#include "motor_base.hpp"
#include "power.hpp"
#include "state.hpp"
#include "usart.h"
#include "ws2812.hpp"
#include "vt_remote.hpp"

#include <cmath>
#include <cinttypes>
#include <cstring>
#include <windshell.hpp>

namespace
{
    void hw_uart_print(const std::string_view str)
    {
        log_raw(str.data(), static_cast<int>(str.size()));
    }

    void cmd_send_buzzer(int tone, int times, int duration)
    {
        if (tone < 1 || tone > 7)
        {
            log_inf("[Buzzer] tone must be 1~7");
            return;
        }
        if (times < 1 || times > 15 || duration < 1 || duration > 511)
        {
            log_inf("[Buzzer] times must be 1..15 and duration 1..511 ms");
            return;
        }

        const auto status = cmd::push(BuzzerCmd{
            .tone = static_cast<uint16_t>(tone), .times = static_cast<uint16_t>(times),
            .duration = static_cast<uint16_t>(duration)
        });
        if (status == osOK)
            log_inf("[Buzzer] queued");
        else
            log_err("[Buzzer] queue error: %d", status);
    }

    void cmd_sys_info()
    {
        log_inf("Zenith Firmware on DM-MC02 (STM32H723VGT6)");
    }

    constexpr uint32_t FLASH_TEST_ADDR = 0x007FE000;

    void cmd_flash_test()
    {
        log_inf("--- W25Q64 Flash Test ---");

        flash::Status st = flash::init();
        if (st != flash::Status::OK)
        {
            log_err("Init FAIL (%d)", static_cast<int>(st));
            return;
        }
        log_inf("[1/5] Init OK");

        flash::ID id{};
        if (flash::read_id(id) != flash::Status::OK)
        {
            log_err("Read flash ID failed");
            return;
        }
        log_inf("      ID: %02X %02X %02X", id.manufacturer_id, id.memory_type, id.capacity);

        if (flash::erase_sector_4k(FLASH_TEST_ADDR) != flash::Status::OK)
        {
            log_err("[2/5] Erase FAIL");
            return;
        }
        log_inf("[2/5] Erase sector @ 0x%08lX OK", static_cast<unsigned long>(FLASH_TEST_ADDR));

        {
            uint8_t rd[32] = {};
            bool all_ff = flash::read(FLASH_TEST_ADDR, rd, sizeof(rd)) == flash::Status::OK;
            for (unsigned i = 0; i < sizeof(rd); ++i)
            {
                if (rd[i] != 0xFF) { all_ff = false; break; }
            }
            log_inf("[3/5] Read after erase: %s", all_ff ? "OK" : "FAIL (not all 0xFF)");
        }

        {
            static uint8_t wr[256];
            static uint8_t rd[256];
            for (unsigned i = 0; i < sizeof(wr); ++i)
                wr[i] = static_cast<uint8_t>(i & 0xFF);

            if (flash::write(FLASH_TEST_ADDR, wr, sizeof(wr)) != flash::Status::OK)
            {
                log_err("[4/5] Write FAIL");
                return;
            }
            const bool match = flash::read(FLASH_TEST_ADDR, rd, sizeof(rd)) == flash::Status::OK &&
                               std::memcmp(wr, rd, sizeof(wr)) == 0;
            log_inf("[4/5] Write 256 bytes: %s", match ? "OK" : "FAIL (mismatch)");
        }

        {
            if (flash::erase_sector_4k(FLASH_TEST_ADDR) != flash::Status::OK)
            {
                log_err("[5/5] Erase FAIL");
                return;
            }

            constexpr uint32_t xaddr = FLASH_TEST_ADDR + 200;
            uint8_t wr[128];
            uint8_t rd[128] = {};
            for (unsigned i = 0; i < sizeof(wr); ++i)
                wr[i] = static_cast<uint8_t>(0xA5);

            if (flash::write(xaddr, wr, sizeof(wr)) != flash::Status::OK)
            {
                log_err("[5/5] Write FAIL");
                return;
            }
            const bool match = flash::read(xaddr, rd, sizeof(rd)) == flash::Status::OK &&
                               std::memcmp(wr, rd, sizeof(wr)) == 0;
            log_inf("[5/5] Cross-page write: %s", match ? "OK" : "FAIL (mismatch)");
        }

        log_inf("--- Test Complete ---");
    }

    fdb_kvdb_t lookup_db(std::string_view key, char (&key_buf)[FDB_KV_NAME_MAX])
    {
        if (!kvdb_service_is_ready())
        {
            log_err("KVDB not initialized");
            return nullptr;
        }
        if (key.size() >= sizeof(key_buf))
        {
            log_err("KV key too long");
            return nullptr;
        }
        key.copy(key_buf, key.size());
        key_buf[key.size()] = '\0';
        return kvdb_service_get();
    }

    void cmd_kv_set(std::string_view key, std::string_view value)
    {
        char key_buf[FDB_KV_NAME_MAX];
        auto db = lookup_db(key, key_buf);
        if (!db) return;

        char val_buf[windshell::DefaultShellConfig::max_line_length + 1];
        value.copy(val_buf, value.size());
        val_buf[value.size()] = '\0';
        fdb_err_t err = fdb_kv_set(db, key_buf, val_buf);
        if (err == FDB_NO_ERR)
            log_inf("KV set OK : '%s' = '%s'", key_buf, val_buf);
        else
            log_err("KV set FAIL: %d", static_cast<int>(err));
    }

    void cmd_kv_get(std::string_view key)
    {
        char key_buf[FDB_KV_NAME_MAX];
        auto db = lookup_db(key, key_buf);
        if (!db) return;

        char val_buf[256];
        fdb_blob blob{};
        const size_t len = fdb_kv_get_blob(db, key_buf,
                                           fdb_blob_make(&blob, val_buf, sizeof(val_buf) - 1));
        if (len > 0) {
            val_buf[len] = '\0';
            log_inf("KV get: '%s' = '%s'", key_buf, val_buf);
        } else {
            log_inf("KV get: '%s' not found", key_buf);
        }
    }

    void cmd_kv_del(std::string_view key)
    {
        char key_buf[FDB_KV_NAME_MAX];
        auto db = lookup_db(key, key_buf);
        if (!db) return;

        fdb_err_t err = fdb_kv_del(db, key_buf);
        if (err == FDB_NO_ERR)
            log_inf("KV del OK : '%s'", key_buf);
        else
            log_err("KV del FAIL: %d", static_cast<int>(err));
    }

    void cmd_imu()
    {
        const auto s = state::get<ImuState>();
        log_inf("accel (m/s^2): %.3f %.3f %.3f", s.accel.x, s.accel.y, s.accel.z);
        log_inf("gyro (rad/s): %.3f %.3f %.3f", s.gyro.x, s.gyro.y, s.gyro.z);
        log_inf("quat (w x y z): %.4f %.4f %.4f %.4f", s.quat.w, s.quat.x, s.quat.y, s.quat.z);
        log_inf("euler (pitch roll yaw, rad): %.3f %.3f %.3f",
                s.euler_angle.pitch, s.euler_angle.roll, s.euler_angle.yaw);
    }

    void cmd_can_diag()
    {
        FDCAN_HandleTypeDef* buses[] = {&hfdcan1, &hfdcan2, &hfdcan3};
        unsigned number = 0;
        for (auto* bus : buses)
        {
            const auto d = motor::MotorBase::snapshotCanBusDiag(bus);
            log_inf("FDCAN%u registered=%" PRIu32 " tx_ok=%" PRIu32 " tx_fail=%" PRIu32
                    " rx_irq=%" PRIu32 " rx_msg=%" PRIu32 " rx_unknown=%" PRIu32
                    " lec=%" PRIu32 " bus_off=%" PRIu32 " tec=%" PRIu32 " rec=%" PRIu32,
                    ++number, motor::MotorBase::registeredCount(bus), d.tx_ok, d.tx_fail,
                    d.rx_irq, d.rx_msg, d.rx_unknown, d.lec, d.bus_off, d.tx_error_cnt, d.rx_error_cnt);
        }
    }

    void cmd_power_status()
    {
        log_inf("PMOS enable: 24V_1=%d 24V_2=%d 5V=%d",
                power::is24v1Enabled(), power::is24v2Enabled(), power::is5vEnabled());
    }

    void cmd_chassis()
    {
        const auto s = state::get<ChassisState>();
        log_inf("chassis online=0x%X timestamp=%" PRIu32 " ms estop=%d",
                s.online_mask, s.timestamp_ms, chassis_cmd::isEmergencyStopped() ? 1 : 0);

        if (s.fault_active || s.fault_flags != 0)
        {
            log_wrn("  FAULT flags=0x%02X wheels=0x%X healthy=%" PRIu32 " ms %s",
                    s.fault_flags, s.fault_wheels, s.fault_healthy_ms,
                    s.fault_active ? "FAULT_SAFE" : "recovering");
        }
        else
        {
            log_inf("  fault: none");
        }
        for (unsigned i = 0; i < 4; ++i)
            log_inf("  ESC%u pos=%7.3f rad  tgt=%7.2f  spd=%7.2f rad/s  cur=%+6.2f A  temp=%2uC  err=%u",
                    i + 1, static_cast<double>(s.position_rad[i]),
                    static_cast<double>(s.target_speed_rad_s[i]),
                    static_cast<double>(s.speed_rad_s[i]),
                    static_cast<double>(s.current_a[i]),
                    static_cast<unsigned>(s.temperature_c[i]), s.error_code[i]);

        const auto req = chassis_cmd::poll();
        if (req.mode == chassis_cmd::Mode::off)
        {
            log_inf("  bench test: idle");
        }
        else if (req.mode == chassis_cmd::Mode::twist)
        {
            log_inf("  bench test: drive vx=%.3f vy=%.3f wz=%.3f (m/s, m/s, rad/s), continuous",
                    static_cast<double>(req.values[0]), static_cast<double>(req.values[1]),
                    static_cast<double>(req.values[2]));
        }
        else
        {
            const char* unit = req.mode == chassis_cmd::Mode::current_a ? "current A"
                                                                       : "speed rad/s";
            log_inf("  bench test: ESC%u target %.3f %s, continuous (motor_stop to halt)",
                    req.wheel + 1, static_cast<double>(req.value), unit);
        }
        log_inf("  loop mode: %s  (cascade speed current | cascade speed speed)",
                chassis_cmd::loopModeName());

        const auto c = state::get<ChassisCommandState>();
        log_inf("  cmd: mode=%u wheel=ESC%u target=%.3f estop=%d",
                static_cast<unsigned>(c.mode), static_cast<unsigned>(c.wheel + 1),
                static_cast<double>(c.target), c.estop ? 1 : 0);
        log_inf("  gains: Kp=%.2f Ki=%.3f Kd=%.3f integral_limit=%.2f max_output=%.2f A",
                static_cast<double>(c.speed_kp[c.wheel]),
                static_cast<double>(c.speed_ki[c.wheel]),
                static_cast<double>(c.speed_kd[c.wheel]),
                static_cast<double>(c.speed_integral_limit[c.wheel]),
                static_cast<double>(c.speed_max_output[c.wheel]));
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

    void apply_led_rgb(const char* tag, int r, int g, int b)
    {
        const auto in_range = [](const int v) { return v >= 0 && v <= 255; };
        if (!in_range(r) || !in_range(g) || !in_range(b))
        {
            log_err("[%s] channels must be 0..255, got (%d, %d, %d)", tag, r, g, b);
            return;
        }
        state::write(LedState{true, static_cast<std::uint8_t>(r), static_cast<std::uint8_t>(g),
                                          static_cast<std::uint8_t>(b)});
        log_inf("[%s] manual colour R=%d G=%d B=%d (led_auto to resume blinking)",
                tag, r, g, b);
    }

    void cmd_led(int r, int g, int b) { apply_led_rgb("led", r, g, b); }
    void cmd_led_rgb(int r, int g, int b) { apply_led_rgb("led_rgb", r, g, b); }

    void cmd_led_on()
    {
        state::write(LedState{true, 255, 255, 255});
        log_inf("[led_on] LED on (white); led_auto to resume blinking");
    }

    void cmd_led_off()
    {
        state::write(LedState{true, 0, 0, 0});
        log_inf("[led_off] LED off; led_auto to resume blinking");
    }

    void cmd_led_auto()
    {
        state::write(LedState{false, 0, 0, 0});
        log_inf("[led] back to the automatic pattern");
    }

    void cmd_speed_limits(int esc, float integral_limit, float max_output)
    {
        if (esc < 0 || esc > 4)
        {
            log_err("[speed_limits] esc must be 0 (all ESCs) or 1..4");
            return;
        }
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
        log_inf("[speed_limits] queued for ESC%d: integral=%.2f, max_output=%.2f A",
                esc, static_cast<double>(integral_limit), static_cast<double>(max_output));
    }

    void cmd_motor(int esc, int milliamps)
    {
        if (esc < 1 || esc > 4)
        {
            log_err("[motor] esc must be 1..4");
            return;
        }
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
        chassis_cmd::armContinuousCurrent(static_cast<std::uint8_t>(esc - 1),
                                           static_cast<float>(milliamps) * 0.001f);
        log_inf("[motor] ESC%d current %d mA, continuous; motor_stop to stop", esc, milliamps);
    }

    void cmd_motor_vel(int esc, int millirad)
    {
        if (esc < 1 || esc > 4)
        {
            log_err("[motor_vel] esc must be 1..4");
            return;
        }
        if (millirad < -60000 || millirad > 60000)
        {
            log_err("[motor_vel] |millirad/s| must be <= 60000 (=60 rad/s)");
            return;
        }
        if (chassis_cmd::isEmergencyStopped())
        {
            log_err("[motor_vel] emergency stop active; send resume first");
            return;
        }
        chassis_cmd::armContinuousSpeed(static_cast<std::uint8_t>(esc - 1),
                                         static_cast<float>(millirad) * 0.001f);
        log_inf("[motor_vel] ESC%d speed %d millirad/s, continuous; use stop to halt", esc, millirad);
    }

    void cmd_bmotor(int esc, int milliamps)
    {
        if (esc < 1 || esc > 4) { log_err("[bmotor] esc must be 1..4"); return; }
        if (milliamps < 0 || milliamps > 1000) { log_err("[bmotor] current must be 0..1000 mA; direction is reverse"); return; }
        if (chassis_cmd::isEmergencyStopped()) { log_err("[bmotor] emergency stop active; send resume first"); return; }
        chassis_cmd::armContinuousCurrent(static_cast<std::uint8_t>(esc - 1), -static_cast<float>(milliamps) * 0.001f);
        log_inf("[bmotor] ESC%d reverse current %d mA, continuous; use stop to halt", esc, milliamps);
    }

    void cmd_bmotor_vel(int esc, int millirad)
    {
        if (esc < 1 || esc > 4) { log_err("[bmotor_vel] esc must be 1..4"); return; }
        if (millirad < 0 || millirad > 60000) { log_err("[bmotor_vel] speed must be 0..60000 mrad/s; direction is reverse"); return; }
        if (chassis_cmd::isEmergencyStopped()) { log_err("[bmotor_vel] emergency stop active; send resume first"); return; }
        chassis_cmd::armContinuousSpeed(static_cast<std::uint8_t>(esc - 1), -static_cast<float>(millirad) * 0.001f);
        log_inf("[bmotor_vel] ESC%d reverse speed %d millirad/s, continuous; use stop to halt", esc, millirad);
    }
    void cmd_motor_stop()
    {
        chassis_cmd::release();
        log_inf("[motor] request released; all wheels go to zero on the next cycle");
    }

    void cmd_stop()
    {
        chassis_cmd::emergencyStop();
        log_wrn("[stop] EMERGENCY STOP latched; all wheels disabled. Send resume to clear.");
    }

    void apply_gains(chassis_cmd::Loop loop, const char* tag,
                     int esc, float kp, float ki, float kd)
    {
        if (esc < 0 || esc > 4)
        {
            log_err("[%s] esc must be 0 (all ESCs) or 1..4", tag);
            return;
        }
        if (kp < 0.0f || ki < 0.0f || kd < 0.0f || kp > 100.0f || ki > 100.0f || kd > 100.0f)
        {
            log_err("[%s] gains must be within 0..100", tag);
            return;
        }
        const std::uint8_t wheel = (esc == 0) ? chassis_cmd::kAllWheels
                                              : static_cast<std::uint8_t>(esc - 1);
        chassis_cmd::setGains(loop, wheel, kp, ki, kd);
        log_inf("[%s] queued for ESC%d: Kp=%.3f Ki=%.3f Kd=%.3f",
                tag, esc, static_cast<double>(kp), static_cast<double>(ki), static_cast<double>(kd));
    }

    void cmd_speed_pid(int esc, float kp, float ki, float kd)
    {
        apply_gains(chassis_cmd::Loop::speed, "speed_pid", esc, kp, ki, kd);
    }

    void cmd_current_pid(int esc, float kp, float ki, float kd)
    {
        apply_gains(chassis_cmd::Loop::current, "current_pid", esc, kp, ki, kd);
    }

    void cmd_pid(int esc, float kp, float ki, float kd)
    {
        apply_gains(chassis_cmd::Loop::speed, "pid", esc, kp, ki, kd);
    }

    void cmd_cascade(std::string_view outer, std::string_view inner)
    {
        std::uint8_t mode = 0xFF;
        const char* desc = "";
        if (outer == "speed" && inner == "current")
        {
            mode = 2;
            desc = "speed -> current";
        }
        else if (outer == "speed" && inner == "speed")
        {
            mode = 0;
            desc = "speed only";
        }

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
            log_err("[drive] vx and vy must be within +-5000 mm/s (=5 m/s)");
            return;
        }
        if (wz_mrad < -10000 || wz_mrad > 10000)
        {
            log_err("[drive] wz must be within +-10000 mrad/s (=10 rad/s)");
            return;
        }
        if (chassis_cmd::isEmergencyStopped())
        {
            log_err("[drive] emergency stop active; send resume first");
            return;
        }
        chassis_cmd::armContinuousTwist(static_cast<float>(vx_mm) * 0.001f,
                                        static_cast<float>(vy_mm) * 0.001f,
                                        static_cast<float>(wz_mrad) * 0.001f);
        log_inf("[drive] vx=%d mm/s vy=%d mm/s wz=%d mrad/s, continuous; motor_stop to halt",
                vx_mm, vy_mm, wz_mrad);
    }

    namespace selftest
    {
        int g_pass = 0;
        int g_fail = 0;

        bool near(const float value, const float expected)
        {
            return std::fabs(value - expected) <= 1.0e-3f * (1.0f + std::fabs(expected));
        }

        void check(const char* name, const std::array<float, 4>& got,
                   const std::array<float, 4>& want)
        {
            bool ok = true;
            for (std::size_t i = 0; i < got.size(); ++i)
            {
                if (!near(got[i], want[i]))
                    ok = false;
            }
            if (ok)
            {
                ++g_pass;
                log_inf("[selftest] PASS %s", name);
            }
            else
            {
                ++g_fail;
                log_err("[selftest] FAIL %s: got %.4f %.4f %.4f %.4f, want %.4f %.4f %.4f %.4f",
                        name, static_cast<double>(got[0]), static_cast<double>(got[1]),
                        static_cast<double>(got[2]), static_cast<double>(got[3]),
                        static_cast<double>(want[0]), static_cast<double>(want[1]),
                        static_cast<double>(want[2]), static_cast<double>(want[3]));
            }
        }
    }

    void cmd_selftest()
    {
        using algo::ChassisTwist;

        algo::MecanumGeometry geom{};
        geom.wheel_radius_m = chassis_def::kWheelRadiusM;
        geom.half_wheelbase_m = chassis_def::kHalfWheelbaseM;
        geom.half_track_m = chassis_def::kHalfTrackM;
        geom.max_wheel_rad_s = chassis_def::kMaxWheelRadS;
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

        const float r = geom.wheel_radius_m;
        const float arm = geom.half_wheelbase_m + geom.half_track_m;

        {
            const float v = 0.5f / r;
            selftest::check("forward vx=0.5",
                            solver.solve(ChassisTwist{.vx_m_s = 0.5f, .vy_m_s = 0.0f, .vw_rad_s = 0.0f}),
                            {v, v, v, v});
        }

        {
            const float v = 0.5f / r;
            selftest::check("strafe vy=0.5 (left)",
                            solver.solve(ChassisTwist{.vx_m_s = 0.0f, .vy_m_s = 0.5f, .vw_rad_s = 0.0f}),
                            {-v, v, v, -v});
        }

        {
            const float v = arm / r;
            selftest::check("spin vw=1 (ccw)",
                            solver.solve(ChassisTwist{.vx_m_s = 0.0f, .vy_m_s = 0.0f, .vw_rad_s = 1.0f}),
                            {-v, v, -v, v});
        }

        {
            const float fl = (0.3f - 0.4f) / r;
            const float fr = (0.3f + 0.4f) / r;
            selftest::check("diagonal vx=0.3 vy=0.4",
                            solver.solve(ChassisTwist{.vx_m_s = 0.3f, .vy_m_s = 0.4f, .vw_rad_s = 0.0f}),
                            {fl, fr, fr, fl});
        }

        {
            const auto out = solver.solve(ChassisTwist{.vx_m_s = 100.0f, .vy_m_s = 0.0f, .vw_rad_s = 0.0f});
            const float want = geom.max_wheel_rad_s;
            selftest::check("saturate vx=100", out, {want, want, want, want});
        }

        {
            const ChassisTwist cmd{.vx_m_s = 0.35f, .vy_m_s = -0.20f, .vw_rad_s = 0.80f};
            const auto wheels = solver.solve(cmd);
            const ChassisTwist back = solver.forward(wheels);
            const bool ok = selftest::near(back.vx_m_s, cmd.vx_m_s) &&
                            selftest::near(back.vy_m_s, cmd.vy_m_s) &&
                            selftest::near(back.vw_rad_s, cmd.vw_rad_s);
            if (ok)
            {
                ++selftest::g_pass;
                log_inf("[selftest] PASS solve->forward round trip");
            }
            else
            {
                ++selftest::g_fail;
                log_err("[selftest] FAIL round trip: got vx=%.4f vy=%.4f vw=%.4f, want %.4f %.4f %.4f",
                        static_cast<double>(back.vx_m_s), static_cast<double>(back.vy_m_s),
                        static_cast<double>(back.vw_rad_s),
                        static_cast<double>(cmd.vx_m_s), static_cast<double>(cmd.vy_m_s),
                        static_cast<double>(cmd.vw_rad_s));
            }
        }

        {
            const ChassisTwist cmd{.vx_m_s = 0.12f, .vy_m_s = 0.34f, .vw_rad_s = -0.56f};
            const auto a = solver.solve(cmd);
            const auto b = solver.solve(cmd);
            bool identical = true;
            for (std::size_t i = 0; i < a.size(); ++i)
            {
                if (a[i] != b[i])
                    identical = false;
            }
            if (identical)
            {
                ++selftest::g_pass;
                log_inf("[selftest] PASS determinism (bit-identical repeats)");
            }
            else
            {
                ++selftest::g_fail;
                log_err("[selftest] FAIL determinism");
            }
        }

        log_inf("[selftest] %d passed, %d failed (r=%.4f m, lx+ly=%.4f m, max=%.1f rad/s)",
                selftest::g_pass, selftest::g_fail, static_cast<double>(r),
                static_cast<double>(arm), static_cast<double>(geom.max_wheel_rad_s));
    }

    void cmd_yaw()
    {
        const auto c = state::get<ChassisCommandState>();
        const auto t = chassis_cmd::yaw();
        log_inf("yaw comp %s, holding=%d", c.yaw_enabled ? "ON" : "OFF", c.yaw_holding ? 1 : 0);
        log_inf("  target=%+.4f rad  current=%+.4f rad  error=%+.4f rad",
                static_cast<double>(c.yaw_target), static_cast<double>(c.yaw_current),
                static_cast<double>(c.yaw_error));
        log_inf("  comp=%+.3f rad/s  Kp=%.3f Kd=%.3f max=%.2f deadband=%.2f rad/s",
                static_cast<double>(c.yaw_comp), static_cast<double>(t.kp),
                static_cast<double>(t.kd), static_cast<double>(t.max_comp_rad_s),
                static_cast<double>(t.cmd_deadband_rad_s));
    }

    void cmd_yaw_switch(std::string_view arg)
    {
        auto t = chassis_cmd::yaw();
        if (arg == "on")
            t.enable = true;
        else if (arg == "off")
            t.enable = false;
        else
        {
            log_err("[yaw] use: yaw on | yaw off | yaw_pid <kp> <kd> | yaw_limit <max_rad_s>");
            return;
        }
        chassis_cmd::setYaw(t);
        log_inf("[yaw] %s requested", t.enable ? "ON" : "OFF");
    }

    // onwall [角度deg] [时间s]：登岛测试用，让 ESC1 相对转指定角度。
    // 默认 180° / 0.25 s。位置环在 chassis_task 里跑，转到位自动停。
    void cmd_onwall(float deg = 180.0f, float time_s = 0.25f)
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
        // 角度走 value 字段，速率由 chassis_task 按 |rad| / kOnWallTimeS 推导。
        chassis_cmd::arm(0, rad, chassis_cmd::Mode::wall_flip, 20000);
        log_inf("[onwall] ESC1 rotate %+.1f deg (%.3f rad), nominal %.2f s",
                static_cast<double>(deg), static_cast<double>(rad),
                static_cast<double>(rad / (rad < 0.0f ? -rad : rad) * 0.25f));
    }

    // wheelhold on|off：单轮角度保持（拨动哪个轮子哪个就转回来）
    void cmd_wheelhold(std::string_view arg)
    {
        if (arg == "on")
        {
            chassis_cmd::setWheelHold(true);
            log_inf("[wheelhold] ON: wheels will hold their current angles");
        }
        else if (arg == "off")
        {
            chassis_cmd::setWheelHold(false);
            log_inf("[wheelhold] OFF");
        }
        else
        {
            log_err("[wheelhold] use: wheelhold on | off");
        }
    }

    void cmd_rc()
    {
        const auto s = remote::stats();
        const auto r = state::get<RemoteState>();
        const auto cc = state::get<CustomControllerState>();
        log_inf("rc online=%d frames=%u dup=%u bytes=%u rejected=%u age=%u ms",
                s.online ? 1 : 0, static_cast<unsigned>(s.vt03_frames),
                static_cast<unsigned>(s.dup_frames), static_cast<unsigned>(s.bytes),
                static_cast<unsigned>(s.push_errors), static_cast<unsigned>(s.age_ms));
        log_inf("  rpl total=%u  vt03=%u  0x0302=%u  0x0304=%u",
                static_cast<unsigned>(s.total_frames), static_cast<unsigned>(s.vt03_frames),
                static_cast<unsigned>(s.cc_frames), static_cast<unsigned>(s.rc_frames));
        log_inf("  sticks lx=%+.3f ly=%+.3f rx=%+.3f ry=%+.3f wheel=%+.3f",
                static_cast<double>(r.lx), static_cast<double>(r.ly), static_cast<double>(r.rx),
                static_cast<double>(r.ry), static_cast<double>(r.wheel));
        log_inf("  switch=%u pause=%u custom_l=%u custom_r=%u trigger=%u keys=0x%04X",
                static_cast<unsigned>(r.switch_state), static_cast<unsigned>(r.pause_btn),
                static_cast<unsigned>(r.custom_left), static_cast<unsigned>(r.custom_right),
                static_cast<unsigned>(r.trigger), static_cast<unsigned>(r.key_mask));
        log_inf("  mouse=%d,%d,%d L%u R%u M%u",
                static_cast<int>(r.mouse_x), static_cast<int>(r.mouse_y),
                static_cast<int>(r.mouse_z), static_cast<unsigned>(r.mouse_left),
                static_cast<unsigned>(r.mouse_right), static_cast<unsigned>(r.mouse_middle));
        log_inf("  custom online=%d frames=%u payload=%02X %02X %02X %02X %02X %02X %02X %02X",
                cc.online ? 1 : 0, static_cast<unsigned>(cc.rx_count),
                static_cast<unsigned>(cc.payload[0]), static_cast<unsigned>(cc.payload[1]),
                static_cast<unsigned>(cc.payload[2]), static_cast<unsigned>(cc.payload[3]),
                static_cast<unsigned>(cc.payload[4]), static_cast<unsigned>(cc.payload[5]),
                static_cast<unsigned>(cc.payload[6]), static_cast<unsigned>(cc.payload[7]));
    }

    void cmd_yaw_pid(float kp, float kd)
    {
        if (kp < 0.0f || kp > 100.0f || kd < 0.0f || kd > 100.0f)
        {
            log_err("[yaw_pid] gains must be within 0..100");
            return;
        }
        auto t = chassis_cmd::yaw();
        t.kp = kp;
        t.kd = kd;
        chassis_cmd::setYaw(t);
        log_inf("[yaw_pid] queued: Kp=%.3f Kd=%.3f", static_cast<double>(kp),
                static_cast<double>(kd));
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
        t.max_comp_rad_s = max_comp;
        t.cmd_deadband_rad_s = deadband;
        chassis_cmd::setYaw(t);
        log_inf("[yaw_limit] queued: max=%.2f rad/s, deadband=%.2f rad/s",
                static_cast<double>(max_comp), static_cast<double>(deadband));
    }

    constexpr windshell::Command CMD_TABLE[] = {
        windshell::make_command<cmd_sys_info>("info", "info"),
        windshell::make_command<cmd_imu>("imu", "imu"),
        windshell::make_command<cmd_can_diag>("can_diag", "can_diag"),
        windshell::make_command<cmd_power_status>("power_status", "power_status"),
        windshell::make_command<cmd_send_buzzer>("buzzer", "buzzer <tone> <times> <duration_ms>"),
        windshell::make_command<cmd_flash_test>("flash_test", "flash_test (erases sector 0x007FE000)"),
        windshell::make_command<cmd_kv_set>("kv_set", "kv_set <key> <value>"),
        windshell::make_command<cmd_kv_get>("kv_get", "kv_get <key>"),
        windshell::make_command<cmd_kv_del>("kv_del", "kv_del <key>"),
        windshell::make_command<cmd_chassis>("chassis", "chassis"),
        windshell::make_command<cmd_motor>("motor", "motor <esc 1-4> <milliamps>"),
        windshell::make_command<cmd_motor_vel>("motor_vel", "motor_vel <esc 1-4> <millirad/s>"),
        windshell::make_command<cmd_bmotor>("bmotor", "bmotor <esc 1-4> <milliamps> (reverse)"),
        windshell::make_command<cmd_bmotor_vel>("bmotor_vel", "bmotor_vel <esc 1-4> <millirad/s> (reverse)"),
        windshell::make_command<cmd_motor_stop>("motor_stop", "motor_stop"),
        windshell::make_command<cmd_stop>("stop", "stop (emergency stop)"),
        windshell::make_command<cmd_estop>("estop", "estop"),
        windshell::make_command<cmd_resume>("resume", "resume"),
        windshell::make_command<cmd_led>("led", "led <r 0-255> <g> <b>"),
        windshell::make_command<cmd_led_auto>("led_auto", "led_auto"),
        windshell::make_command<cmd_led_rgb>("led_rgb", "led_rgb <r 0-255> <g> <b>"),
        windshell::make_command<cmd_led_on>("led_on", "led_on"),
        windshell::make_command<cmd_led_off>("led_off", "led_off"),
        windshell::make_command<cmd_speed_limits>("speed_limits", "speed_limits <esc 0-4> <integral_limit> <max_output_a>"),
        windshell::make_command<cmd_selftest>("selftest", "selftest"),
        windshell::make_command<cmd_drive>("drive", "drive <vx_mm_s> <vy_mm_s> <wz_mrad_s>"),
        windshell::make_command<cmd_pid>("pid", "pid <esc 0-4> <kp> <ki> <kd>"),
        windshell::make_command<cmd_speed_pid>("speed_pid", "speed_pid <esc 0-4> <kp> <ki> <kd>"),
        windshell::make_command<cmd_current_pid>("current_pid", "current_pid <esc 0-4> <kp> <ki> <kd>"),
        windshell::make_command<cmd_cascade>("cascade", "cascade speed current|speed speed"),
        windshell::make_command<cmd_yaw>("yaw", "yaw  (show heading compensation state)"),
        windshell::make_command<cmd_yaw_switch>("yaw_switch", "yaw on|off"),
        windshell::make_command<cmd_yaw_pid>("yaw_pid", "yaw_pid <kp> <kd>"),
        windshell::make_command<cmd_yaw_limit>("yaw_limit", "yaw_limit <max_rad_s> <deadband_rad_s>"),
        windshell::make_command<cmd_onwall>("onwall", "onwall [deg] [time_s]  (ESC1 relative rotate for wall test)"),
        windshell::make_command<cmd_wheelhold>("wheelhold", "wheelhold on|off  (per-wheel angle hold)"),
        windshell::make_command<cmd_rc>("rc", "rc  (show VT03/VT13 remote link state)"),
    };

    alignas(32) windshell::DmaRingBuffer<256> g_rb __attribute__((section(".RAM_D2")));
    windshell::Shell shell(CMD_TABLE, hw_uart_print);

    struct InputBatch
    {
        char data[g_rb.size()];
        size_t size;

        void feed(std::string_view span)
        {
            size += span.copy(data + size, span.size());
        }
    };
}

extern "C" void StartShellTask(void*)
{
    g_rb.reset();
    if (HAL_UART_Receive_DMA(&huart10, g_rb.data(), g_rb.size()) != HAL_OK)
    {
        log_err("WindShell: UART10 RX DMA init failed");
        osThreadExit();
    }

    static InputBatch batch;
    shell.show_prompt();
    for (;;)
    {
        const auto ndtr = __HAL_DMA_GET_COUNTER(huart10.hdmarx);
        batch.size = 0;
        const auto result = g_rb.sync_and_feed(batch, ndtr);
        if (result.status == windshell::DmaSyncStatus::invalid_ndtr)
        {
            log_err("WindShell: invalid UART10 RX DMA count");
            osThreadExit();
        }
        shell.feed(std::string_view(batch.data, result.bytes_fed));
        osDelay(1);
    }
}
