// 系统 / 硬件 Shell 命令实现。
// 底盘相关命令在 cmds_chassis.cpp。

#include "cmds_system.hpp"
#include "chassis_cmd.hpp"
#include "cmd_queue.hpp"
#include "cmsis_os2.h"
#include "fdcan.h"
#include "flash.hpp"
#include "kvdb_service.h"
#include "logging.h"
#include "motor_base.hpp"
#include "power.hpp"
#include "state.hpp"
#include "ui_dashboard.hpp"
#include "ui_draw.hpp"
#include "vt_remote.hpp"
#include "ins_task.hpp"
#include <cinttypes>
#include <cstring>

// freertos.c 里定义的任务句柄（C 链接），排障时读一下
extern "C" {
extern osThreadId_t vofaTaskHandle;
}

namespace shell_system
{
    namespace
    {
        constexpr std::uint32_t FLASH_TEST_ADDR = 0x007FE000;

        void apply_led_rgb(const char* tag, int r, int g, int b)
        {
            const auto in_range = [](int v){ return v >= 0 && v <= 255; };
            if (!in_range(r) || !in_range(g) || !in_range(b))
            {
                log_err("[%s] channels must be 0..255, got (%d, %d, %d)", tag, r, g, b);
                return;
            }
            state::write(LedState{true,
                static_cast<std::uint8_t>(r),
                static_cast<std::uint8_t>(g),
                static_cast<std::uint8_t>(b)});
            log_inf("[%s] manual colour R=%d G=%d B=%d (led_auto to resume)",
                    tag, r, g, b);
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
    } // anonymous namespace

    void cmd_sys_info()
    {
        log_inf("Zenith Firmware on DM-MC02 (STM32H723VGT6)");
        // 排障用：vofa 任务句柄。为 0 说明 osThreadNew 失败（堆不够）。
        log_inf("vofa task=%p", (void*)vofaTaskHandle);
        log_inf("vofa mode=%d sent=%lu fail=%lu last_rc=%lu",
                VofaGetMode(),
                static_cast<unsigned long>(VofaSentFrames()),
                static_cast<unsigned long>(VofaFailedFrames()),
                static_cast<unsigned long>(VofaLastResult()));
    }

    void cmd_imu()
    {
        const auto s = state::get<ImuState>();
        log_inf("accel (m/s^2): %.3f %.3f %.3f",
                static_cast<double>(s.accel.x),
                static_cast<double>(s.accel.y),
                static_cast<double>(s.accel.z));
        log_inf("gyro (rad/s): %.3f %.3f %.3f",
                static_cast<double>(s.gyro.x),
                static_cast<double>(s.gyro.y),
                static_cast<double>(s.gyro.z));
        log_inf("quat (w x y z): %.4f %.4f %.4f %.4f",
                static_cast<double>(s.quat.w), static_cast<double>(s.quat.x),
                static_cast<double>(s.quat.y), static_cast<double>(s.quat.z));
        log_inf("euler (pitch roll yaw, rad): %.3f %.3f %.3f",
                static_cast<double>(s.euler_angle.pitch),
                static_cast<double>(s.euler_angle.roll),
                static_cast<double>(s.euler_angle.yaw));
    }

    // 手动重标定陀螺零偏：必须在车完全静止时发，由 ins 任务真正执行。
    void cmd_imu_cal()
    {
        const auto ch = state::get<ChassisState>();
        float max_speed = 0.0f;
        for (const float speed : ch.speed_rad_s)
        {
            const float mag = std::fabs(speed);
            if (mag > max_speed) max_speed = mag;
        }
        if (max_speed > 0.5f)
        {
            log_wrn("[imu_cal] wheels still moving (max %.2f rad/s), stop first",
                    static_cast<double>(max_speed));
        }
        RequestImuCalibration();
        log_inf("[imu_cal] requested; ins task re-zeroes the gyro when still");
    }

    // VOFA+ JustFloat 数据流开关（SC4/SC5 功率 23 通道）。
    // 注意：VOFA 与 Shell 共用 USB CDC（COM21），打开后 shell 输出会变成乱码，
    // 这是硬件层面的限制（同一个 CDC 端点），不是 bug。
    void cmd_vofa(std::string_view mode)
    {
        if (mode == "off")
        {
            VofaSetMode(0);
            log_inf("[vofa] OFF: shell console restored");
        }
        else if (mode == "on" || mode == "power")
        {
            VofaSetMode(1);
            log_inf("[vofa] ON: 23ch power stream @100 Hz on UART10, shell is garbled now");
            log_inf("       ch0-3 cmd_raw, ch4-7 rotor_rpm, ch8 P_pred_init,");
            log_inf("       ch9 P_pred_lim, ch10 P_target, ch11 chassis_power,");
            log_inf("       ch12 motor_power, ch13 vbat, ch14 scale, ch15 was_limited,");
            log_inf("       ch16 energy_pct, ch17 p_ref_w, ch18 boost_eff_w, ch19 t_ms,");
            log_inf("       ch20 P_meas_lpf, ch21 outer_corr, ch22 P_eff");
        }
        else
        {
            log_err("[vofa] usage: vofa on | power | off");
        }
    }

    // 自定义 UI 仪表盘：ui on|off|test
    void cmd_ui(std::string_view arg)
    {
        if (arg == "on")
        {
            ui_dashboard::setEnabled(true);
            log_inf("[ui] ON (10 Hz, 2 layers per tick on USART1)");
        }
        else if (arg == "off")
        {
            ui_dashboard::setEnabled(false);
            log_inf("[ui] OFF");
        }
        else if (arg == "test")
        {
            ui_dashboard::selfTest();
            log_inf("[ui] self-test frame sent (look for ZENITH UI on screen)");
        }
        else
        {
            log_err("[ui] usage: ui on | off | test");
        }
        log_inf("[ui] enabled=%u sent=%lu dropped=%lu",
                ui_dashboard::enabled() ? 1U : 0U,
                static_cast<unsigned long>(ui_dashboard::sentFrames()),
                static_cast<unsigned long>(ui_dashboard::droppedFrames()));
    }

    // UI 发送链路诊断：ui_stat
    void cmd_ui_stat()
    {
        const auto s = ui::stats();
        log_inf("[ui] attempts=%lu ok=%lu fail=%lu aborts=%lu last_rc=%lu",
                static_cast<unsigned long>(s.attempts),
                static_cast<unsigned long>(s.ok),
                static_cast<unsigned long>(s.fail),
                static_cast<unsigned long>(s.aborts),
                static_cast<unsigned long>(s.last_rc));
        log_inf("  gState=%lu RxState=%lu dma_tx_linked=%u",
                static_cast<unsigned long>(s.g_state),
                static_cast<unsigned long>(s.rx_state),
                s.dma_tx_linked ? 1U : 0U);
    }

    // 裁判系统状态（PM02 User 口 → USART1）。
    // 先看 rx_bytes 是否在涨：涨 = 接线对了；不涨 = 电平/线序/裁判没发。
    void cmd_referee()
    {
        const auto r = state::get<RefereeState>();

        log_inf("[referee] %s   rx_bytes=%lu bursts=%lu  rs=%lu ph=%lu",
                r.online ? "ONLINE" : "OFFLINE",
                static_cast<unsigned long>(r.rx_bytes),
                static_cast<unsigned long>(r.rx_bursts),
                static_cast<unsigned long>(r.robot_status_frames),
                static_cast<unsigned long>(r.power_heat_frames));
        log_inf("  age: rs=%lu ms  ph=%lu ms   overflow=%lu push_err=%lu",
                static_cast<unsigned long>(r.robot_status_age_ms),
                static_cast<unsigned long>(r.power_heat_age_ms),
                static_cast<unsigned long>(r.ring_overflow),
                static_cast<unsigned long>(r.push_errors));
        log_inf("  id=%u level=%u hp=%u/%u  chassis_limit=%u W  chassis_out=%u",
                static_cast<unsigned>(r.robot_id),
                static_cast<unsigned>(r.robot_level),
                static_cast<unsigned>(r.current_hp),
                static_cast<unsigned>(r.maximum_hp),
                static_cast<unsigned>(r.chassis_power_limit_w),
                static_cast<unsigned>(r.chassis_output_on));
        log_inf("  chassis: %.2f V  %.2f A  %.2f W   buffer_energy=%u J",
                static_cast<double>(r.chassis_voltage_v),
                static_cast<double>(r.chassis_current_a),
                static_cast<double>(r.chassis_power_w),
                static_cast<unsigned>(r.buffer_energy_j));
    }

    void cmd_can_diag()
    {
        FDCAN_HandleTypeDef* buses[] = {&hfdcan1, &hfdcan2, &hfdcan3};
        unsigned number = 0;
        for (auto* bus : buses)
        {
            const auto d = motor::MotorBase::snapshotCanBusDiag(bus);
            log_inf("FDCAN%u motors=%" PRIu32 " cbs=%" PRIu32 " alive=%u guard=%" PRIu32
                    " tx_ok=%" PRIu32 " tx_fail=%" PRIu32
                    " rx_irq=%" PRIu32 " rx_msg=%" PRIu32 " rx_unknown=%" PRIu32
                    " lec=%" PRIu32 " bus_off=%" PRIu32 " tec=%" PRIu32 " rec=%" PRIu32,
                    ++number,
                    motor::MotorBase::registeredMotorCount(bus),
                    motor::MotorBase::registeredCallbackCount(bus),
                    motor::MotorBase::rxSeen(bus) ? 1U : 0U,
                    motor::MotorBase::txGuardLeftMs(bus),
                    d.tx_ok, d.tx_fail, d.rx_irq, d.rx_msg, d.rx_unknown,
                    d.lec, d.bus_off, d.tx_error_cnt, d.rx_error_cnt);
        }
    }

    // 清零后等 1 s，读到的计数就是帧率
    void cmd_can_rate()
    {
        FDCAN_HandleTypeDef* buses[] = {&hfdcan1, &hfdcan2, &hfdcan3};
        for (auto* bus : buses)
            (void)motor::MotorBase::snapshotCanBusDiag(bus, true);

        osDelay(1000U);

        unsigned number = 0;
        log_inf("CAN rate (1 s window after reset):");
        for (auto* bus : buses)
        {
            const auto d = motor::MotorBase::snapshotCanBusDiag(bus);
            log_inf("  FDCAN%u tx=%" PRIu32 "/s rx=%" PRIu32 "/s unk=%" PRIu32
                    "/s tx_fail=%" PRIu32 " bus_off=%" PRIu32 " tec=%" PRIu32 " rec=%" PRIu32,
                    ++number,
                    d.tx_ok, d.rx_msg, d.rx_unknown,
                    d.tx_fail, d.bus_off, d.tx_error_cnt, d.rx_error_cnt);
        }
    }

    void cmd_power_status()
    {
        log_inf("PMOS enable: 24V_1=%d 24V_2=%d 5V=%d",
                power::is24v1Enabled(), power::is24v2Enabled(), power::is5vEnabled());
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
        chassis_cmd::noteAlarmSource(4);
        const auto status = cmd::push(BuzzerCmd{
            .tone     = static_cast<std::uint16_t>(tone),
            .times    = static_cast<std::uint16_t>(times),
            .duration = static_cast<std::uint16_t>(duration),
        });
        if (status == osOK)
            log_inf("[Buzzer] queued");
        else
            log_err("[Buzzer] queue error: %d", status);
    }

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
        log_inf("      ID: %02X %02X %02X",
                id.manufacturer_id, id.memory_type, id.capacity);

        if (flash::erase_sector_4k(FLASH_TEST_ADDR) != flash::Status::OK)
        {
            log_err("[2/5] Erase FAIL");
            return;
        }
        log_inf("[2/5] Erase sector @ 0x%08lX OK",
                static_cast<unsigned long>(FLASH_TEST_ADDR));

        {
            std::uint8_t rd[32] = {};
            bool all_ff = flash::read(FLASH_TEST_ADDR, rd, sizeof(rd)) == flash::Status::OK;
            for (unsigned i = 0; i < sizeof(rd); ++i)
                if (rd[i] != 0xFF) { all_ff = false; break; }
            log_inf("[3/5] Read after erase: %s", all_ff ? "OK" : "FAIL (not all 0xFF)");
        }

        {
            static std::uint8_t wr[256], rd[256];
            for (unsigned i = 0; i < sizeof(wr); ++i)
                wr[i] = static_cast<std::uint8_t>(i & 0xFF);
            if (flash::write(FLASH_TEST_ADDR, wr, sizeof(wr)) != flash::Status::OK)
            {
                log_err("[4/5] Write FAIL");
                return;
            }
            const bool match =
                flash::read(FLASH_TEST_ADDR, rd, sizeof(rd)) == flash::Status::OK &&
                std::memcmp(wr, rd, sizeof(wr)) == 0;
            log_inf("[4/5] Write 256 bytes: %s", match ? "OK" : "FAIL (mismatch)");
        }

        {
            if (flash::erase_sector_4k(FLASH_TEST_ADDR) != flash::Status::OK)
            {
                log_err("[5/5] Erase FAIL");
                return;
            }
            constexpr std::uint32_t xaddr = FLASH_TEST_ADDR + 200;
            std::uint8_t wr[128], rd[128] = {};
            for (unsigned i = 0; i < sizeof(wr); ++i)
                wr[i] = 0xA5;
            if (flash::write(xaddr, wr, sizeof(wr)) != flash::Status::OK)
            {
                log_err("[5/5] Write FAIL");
                return;
            }
            const bool match =
                flash::read(xaddr, rd, sizeof(rd)) == flash::Status::OK &&
                std::memcmp(wr, rd, sizeof(wr)) == 0;
            log_inf("[5/5] Cross-page write: %s", match ? "OK" : "FAIL (mismatch)");
        }
        log_inf("--- Test Complete ---");
    }

    void cmd_kv_set(std::string_view key, std::string_view value)
    {
        char key_buf[FDB_KV_NAME_MAX];
        auto db = lookup_db(key, key_buf);
        if (!db) return;
        char val_buf[128 + 1];
        const std::size_t n = value.size() < sizeof(val_buf) - 1
                                  ? value.size() : sizeof(val_buf) - 1;
        value.copy(val_buf, n);
        val_buf[n] = '\0';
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
        const std::size_t len = fdb_kv_get_blob(
            db, key_buf, fdb_blob_make(&blob, val_buf, sizeof(val_buf) - 1));
        if (len > 0)
        {
            val_buf[len] = '\0';
            log_inf("KV get: '%s' = '%s'", key_buf, val_buf);
        }
        else
        {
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

    void cmd_led(int r, int g, int b)    { apply_led_rgb("led",     r, g, b); }
    void cmd_led_rgb(int r, int g, int b){ apply_led_rgb("led_rgb", r, g, b); }

    void cmd_led_on()
    {
        state::write(LedState{true, 255, 255, 255});
        log_inf("[led_on] LED on (white); led_auto to resume");
    }

    void cmd_led_off()
    {
        state::write(LedState{true, 0, 0, 0});
        log_inf("[led_off] LED off; led_auto to resume");
    }

    void cmd_led_auto()
    {
        state::write(LedState{false, 0, 0, 0});
        log_inf("[led] back to the automatic pattern");
    }

    void cmd_rc()
    {
        const auto s  = remote::stats();
        const auto r  = state::get<RemoteState>();
        const auto cc = state::get<CustomControllerState>();
        log_inf("rc online=%d frames=%u bytes=%u rejected=%u age=%u ms",
                s.online ? 1 : 0,
                static_cast<unsigned>(s.vt03_frames),
                static_cast<unsigned>(s.bytes),
                static_cast<unsigned>(s.push_errors),
                static_cast<unsigned>(s.age_ms));
        log_inf("  rpl total=%u  vt03=%u  0x0302=%u  0x0304=%u",
                static_cast<unsigned>(s.total_frames),
                static_cast<unsigned>(s.vt03_frames),
                static_cast<unsigned>(s.cc_frames),
                static_cast<unsigned>(s.rc_frames));
        log_inf("  sticks lx=%+.3f ly=%+.3f rx=%+.3f ry=%+.3f wheel=%+.3f",
                static_cast<double>(r.lx), static_cast<double>(r.ly),
                static_cast<double>(r.rx), static_cast<double>(r.ry),
                static_cast<double>(r.wheel));
        log_inf("  switch=%u pause=%u custom_l=%u custom_r=%u trigger=%u keys=0x%04X",
                static_cast<unsigned>(r.switch_state),
                static_cast<unsigned>(r.pause_btn),
                static_cast<unsigned>(r.custom_left),
                static_cast<unsigned>(r.custom_right),
                static_cast<unsigned>(r.trigger),
                static_cast<unsigned>(r.key_mask));
        log_inf("  mouse=%d,%d,%d L%u R%u M%u",
                static_cast<int>(r.mouse_x),
                static_cast<int>(r.mouse_y),
                static_cast<int>(r.mouse_z),
                static_cast<unsigned>(r.mouse_left),
                static_cast<unsigned>(r.mouse_right),
                static_cast<unsigned>(r.mouse_middle));
        log_inf("  custom online=%d frames=%u payload=%02X %02X %02X %02X "
                "%02X %02X %02X %02X",
                cc.online ? 1 : 0,
                static_cast<unsigned>(cc.rx_count),
                static_cast<unsigned>(cc.payload[0]),
                static_cast<unsigned>(cc.payload[1]),
                static_cast<unsigned>(cc.payload[2]),
                static_cast<unsigned>(cc.payload[3]),
                static_cast<unsigned>(cc.payload[4]),
                static_cast<unsigned>(cc.payload[5]),
                static_cast<unsigned>(cc.payload[6]),
                static_cast<unsigned>(cc.payload[7]));
    }

} // namespace shell_system
