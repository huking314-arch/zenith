#include "shell_task.hpp"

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
    };

    alignas(32) windshell::DmaRingBuffer<256> g_rb __attribute__((section(".RAM_D2")));
    windshell::Shell shell(CMD_TABLE, hw_uart_print);

    // Copy both DMA spans before invoking handlers: UART echo and flash writes can block.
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
