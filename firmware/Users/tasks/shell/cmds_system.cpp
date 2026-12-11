// 系统 / 硬件 Shell 命令实现。
// 底盘相关命令在 cmds_chassis.cpp。

#include "cmds_system.hpp"
#include "cmd_queue.hpp"
#include "cmsis_os2.h"
#include "fdcan.h"
#include "flash.hpp"
#include "kvdb_service.h"
#include "logging.h"
#include "motor_base.hpp"
#include "power.hpp"
#include "state.hpp"
#include "vt_remote.hpp"
#include <cinttypes>
#include <cstring>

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
                    ++number,
                    motor::MotorBase::registeredCount(bus),
                    d.tx_ok, d.tx_fail, d.rx_irq, d.rx_msg, d.rx_unknown,
                    d.lec, d.bus_off, d.tx_error_cnt, d.rx_error_cnt);
        }
    }

    // SC0：先清零统计，再等 1 s，读到的计数就是「每秒帧率」，
    // 正好对应验收判据（tx≈500/s、rx≈2000/s、tx_fail==0）
    void cmd_can_rate()
    {
        FDCAN_HandleTypeDef* buses[] = {&hfdcan1, &hfdcan2, &hfdcan3};
        for (auto* bus : buses)
            (void)motor::MotorBase::snapshotCanBusDiag(bus, true);

        osDelay(1000U);

        unsigned number = 0;
        log_inf("CAN 速率（清零后 1 s 计数 = 帧/秒）:");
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
