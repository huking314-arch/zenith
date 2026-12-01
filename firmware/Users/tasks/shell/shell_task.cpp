#include "shell_task.hpp"
#include "cmsis_os2.h"
#include "usart.h"

#include "cmd_types.h"
#include "cmd_queue.hpp"
#include "flash.hpp"
#include "kvdb_service.h"
#include "logging.h"

#include "arm_task.hpp"
#include "motor_base.hpp"
#include "state.hpp"

#include <ArmCommand.hpp>

extern "C" {
#include <flashdb.h>
}
#include <windshell.hpp>
#include <algorithm>
#include <cmath>
#include <cstring>
#include <cstdio>

namespace
{
    fdb_kvdb_t g_kvdb = nullptr;

    void hw_uart_print(const std::string_view str)
    {
        log_raw(str.data(), static_cast<int>(str.size()));
    }

    void cmd_send_buzzer(int tone, int times, int duration)
    {
        if (tone < 0 || tone > 7)
        {
            log_inf("[Buzzer] tone must be 1~7");
            return;
        }
        if (times < 1 || duration < 1)
        {
            log_inf("[Buzzer] invalid times or duration");
            return;
        }

        cmd::push(BuzzerCmd{
            .tone = static_cast<uint16_t>(tone), .times = static_cast<uint16_t>(times),
            .duration = static_cast<uint16_t>(duration)
        });
        log_inf("[Buzzer] successfully sent cmd.");
    }

    void cmd_sys_info()
    {
        log_inf("Windshell OS v0.1 running on 4Pi.");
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
        flash::read_id(id);
        log_inf("      ID: %02X %02X %02X", id.manufacturer_id, id.memory_type, id.capacity);

        if (flash::erase_sector_4k(FLASH_TEST_ADDR) != flash::Status::OK)
        {
            log_err("[2/5] Erase FAIL");
            return;
        }
        log_inf("[2/5] Erase sector @ 0x%08lX OK", static_cast<unsigned long>(FLASH_TEST_ADDR));

        {
            uint8_t rd[32] = {};
            flash::read(FLASH_TEST_ADDR, rd, sizeof(rd));
            bool all_ff = true;
            for (unsigned i = 0; i < sizeof(rd); ++i)
            {
                if (rd[i] != 0xFF) { all_ff = false; break; }
            }
            log_inf("[3/5] Read after erase: %s", all_ff ? "OK" : "FAIL (not all 0xFF)");
        }

        {
            uint8_t wr[256];
            uint8_t rd[256] = {};
            for (unsigned i = 0; i < sizeof(wr); ++i)
                wr[i] = static_cast<uint8_t>(i & 0xFF);

            if (flash::write(FLASH_TEST_ADDR, wr, sizeof(wr)) != flash::Status::OK)
            {
                log_err("[4/5] Write FAIL");
                return;
            }
            flash::read(FLASH_TEST_ADDR, rd, sizeof(rd));
            bool match = (std::memcmp(wr, rd, sizeof(wr)) == 0);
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
            flash::read(xaddr, rd, sizeof(rd));
            bool match = (std::memcmp(wr, rd, sizeof(wr)) == 0);
            log_inf("[5/5] Cross-page write: %s", match ? "OK" : "FAIL (mismatch)");
        }

        log_inf("--- Test Complete ---");
    }

    void cmd_kv_set(std::string_view key, std::string_view value)
    {
        if (g_kvdb == nullptr)
        {
            log_err("KVDB not initialized");
            return;
        }

        char key_buf[64];
        char val_buf[256];

        size_t klen = (key.size() < sizeof(key_buf) - 1) ? key.size() : sizeof(key_buf) - 1;
        std::memcpy(key_buf, key.data(), klen);
        key_buf[klen] = '\0';

        size_t vlen = (value.size() < sizeof(val_buf) - 1) ? value.size() : sizeof(val_buf) - 1;
        std::memcpy(val_buf, value.data(), vlen);
        val_buf[vlen] = '\0';

        fdb_err_t err = fdb_kv_set(g_kvdb, key_buf, val_buf);
        if (err == FDB_NO_ERR)
            log_inf("KV set OK : '%s' = '%s'", key_buf, val_buf);
        else
            log_err("KV set FAIL: %d", static_cast<int>(err));
    }

    void cmd_kv_get(std::string_view key)
    {
        if (g_kvdb == nullptr)
        {
            log_err("KVDB not initialized");
            return;
        }

        char key_buf[64];
        size_t klen = (key.size() < sizeof(key_buf) - 1) ? key.size() : sizeof(key_buf) - 1;
        std::memcpy(key_buf, key.data(), klen);
        key_buf[klen] = '\0';

        char val_buf[256];
        fdb_blob blob{};
        const size_t len = fdb_kv_get_blob(g_kvdb, key_buf,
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
        if (g_kvdb == nullptr)
        {
            log_err("KVDB not initialized");
            return;
        }

        char key_buf[64];
        size_t klen = (key.size() < sizeof(key_buf) - 1) ? key.size() : sizeof(key_buf) - 1;
        std::memcpy(key_buf, key.data(), klen);
        key_buf[klen] = '\0';

        fdb_err_t err = fdb_kv_del(g_kvdb, key_buf);
        if (err == FDB_NO_ERR)
            log_inf("KV del OK : '%s'", key_buf);
        else
            log_err("KV del FAIL: %d", static_cast<int>(err));
    }

    void cmd_motor_enable(int id)
    {
        if (id < 0 || id >= static_cast<int>(g_joints.size()))
        {
            log_err("[Motor] invalid id %d, range 0~%zu", id, g_joints.size() - 1);
            return;
        }
        if (g_joints[id]->enable())
            log_inf("[Motor] enable id=%d OK", id);
        else
            log_err("[Motor] enable id=%d FAIL", id);
    }

    void cmd_motor_disable(int id)
    {
        if (id < 0 || id >= static_cast<int>(g_joints.size()))
        {
            log_err("[Motor] invalid id %d, range 0~%zu", id, g_joints.size() - 1);
            return;
        }
        if (g_joints[id]->disable())
            log_inf("[Motor] disable id=%d OK", id);
        else
            log_err("[Motor] disable id=%d FAIL", id);
    }

    void cmd_motor_zero(int id)
    {
        if (id < 0 || id >= static_cast<int>(g_joints.size()))
        {
            log_err("[Motor] invalid id %d, range 0~%zu", id, g_joints.size() - 1);
            return;
        }
        if (g_joints[id]->setZeroPoint())
            log_inf("[Motor] zero id=%d OK", id);
        else
            log_err("[Motor] zero id=%d FAIL", id);
    }

    void cmd_motor_send_mit(int id, float p, float v, float t, float kp, float kd)
    {
        if (id < 0 || id >= 6)
        {
            log_err("[Motor] invalid id %d, range 0~5", id);
            return;
        }
        florid::usb::JointCommandPacket cmd{};
        cmd.q[id]  = p;
        cmd.dq[id] = v;
        cmd.tau[id] = t;
        cmd.kp[id]  = kp;
        cmd.kd[id]  = kd;
        state::write(cmd);
        log_inf("[Motor] send_mit id=%d p=%.3f v=%.3f t=%.3f kp=%.3f kd=%.3f", id, p, v, t, kp, kd);
    }

    void cmd_motor_torque_test(int id, float torque_nm, int duration_ms, float kd)
    {
        if (id < 0 || id >= static_cast<int>(g_joints.size()))
        {
            log_err("[Motor] invalid id %d, range 0~%zu", id, g_joints.size() - 1);
            return;
        }
        if (duration_ms <= 0)
        {
            log_err("[Motor] duration_ms must be > 0");
            return;
        }

        duration_ms = std::clamp(duration_ms, 1, 2000);
        torque_nm = std::clamp(torque_nm, -3.0f, 3.0f);
        kd = std::clamp(kd, 0.0f, 2.0f);

        auto* joint = g_joints[id];
        const uint32_t start = osKernelGetTickCount();
        const uint32_t duration_ticks = static_cast<uint32_t>(duration_ms);
        const uint32_t suppress_ms = static_cast<uint32_t>(duration_ms + 100);
        suppressDampDisableFor(suppress_ms);
        (void)joint->enable();

        log_inf("[Motor] torque_test start id=%d t=%.3f kd=%.3f duration=%dms",
                id, static_cast<double>(torque_nm), static_cast<double>(kd), duration_ms);

        while ((osKernelGetTickCount() - start) < duration_ticks)
        {
            suppressDampDisableFor(100);
            const auto fb = joint->feedback();
            (void)joint->sendMitFrame(fb.position_rad, 0.0f, 0.0f, kd, torque_nm);
            osDelay(2);
        }

        (void)joint->sendMitFrame(joint->feedback().position_rad, 0.0f, 0.0f, 0.0f, 0.0f);
        log_inf("[Motor] torque_test done id=%d", id);
    }

    void cmd_motor_get(int id)
    {
        if (id < 0 || id >= static_cast<int>(g_joints.size()))
        {
            log_err("[Motor] invalid id %d, range 0~%zu", id, g_joints.size() - 1);
            return;
        }
        const auto fb = g_joints[id]->feedback();
        const auto st = g_joints[id]->status();
        log_inf("[Motor] id=%d", id);
        log_inf("  enabled   : %s", st == 1 ? "true" : "false");
        log_inf("  online    : %s", g_joints[id]->isOnline() ? "true" : "false");
        log_inf("  pos_rad   : %.4f", fb.position_rad);
        log_inf("  vel_rps   : %.4f", fb.speed_rad_s);
        log_inf("  tor_nm    : %.4f", fb.torque_nm);
        log_inf("  current_a : %.4f", fb.current_a);
        log_inf("  status    : %u (%s)", st, g_joints[id]->statusStr());
        log_inf("  updated_ms: %lu", static_cast<unsigned long>(g_joints[id]->updatedAtMs()));
    }

    void cmd_gripper_get()
    {
        if (g_gripper == nullptr)
        {
            log_err("[Gripper] not available (nullptr)");
            return;
        }

        const auto fb = g_gripper->feedback();
        const auto st = g_gripper->status();
        log_inf("[Gripper]");
        log_inf("  enabled   : %s", st == 1 ? "true" : "false");
        log_inf("  online    : %s", g_gripper->isOnline() ? "true" : "false");
        log_inf("  pos_rad   : %.4f", fb.position_rad);
        log_inf("  vel_rps   : %.4f", fb.speed_rad_s);
        log_inf("  tor_nm    : %.4f", fb.torque_nm);
        log_inf("  current_a : %.4f", fb.current_a);
        log_inf("  status    : %u (%s)", st, g_gripper->statusStr());
        log_inf("  updated_ms: %lu", static_cast<unsigned long>(g_gripper->updatedAtMs()));
    }

    void cmd_gripper_send(float p, float v, float t, float kp, float kd)
    {
        if (g_gripper == nullptr)
        {
            log_err("[Gripper] not available (nullptr)");
            return;
        }

        t = std::clamp(t, -3.0f, 3.0f);
        kp = std::clamp(kp, 0.0f, 20.0f);
        kd = std::clamp(kd, 0.0f, 2.0f);
        suppressDampDisableFor(200);
        (void)g_gripper->enable();
        const bool sent = g_gripper->sendMitFrame(
            p * g_gripper_dir,
            v * g_gripper_dir,
            kp,
            kd,
            t * g_gripper_dir);
        log_inf("[Gripper] send p=%.3f v=%.3f t=%.3f kp=%.3f kd=%.3f %s",
                static_cast<double>(p),
                static_cast<double>(v),
                static_cast<double>(t),
                static_cast<double>(kp),
                static_cast<double>(kd),
                sent ? "OK" : "FAIL");
    }

    void cmd_arm_switch_mode(int mode)
    {
        switch (mode)
        {
        case 1:
            switchToDamp();
            log_inf("[Arm] switch mode -> DAMP");
            break;
        case 2:
            switchToDrag();
            log_inf("[Arm] switch mode -> DRAG");
            break;
        case 3:
            switchToPc();
            log_inf("[Arm] switch mode -> PC");
            break;
        case 4:
            switchToPowerOff();
            log_inf("[Arm] switch mode -> POWER_OFF");
            break;
        default:
            log_err("[Arm] unknown mode %d, valid: 1=damp 2=drag 3=pc 4=poweroff", mode);
            return;
        }
    }

    constexpr windshell::Command CMD_TABLE[] = {
        windshell::make_command<cmd_send_buzzer>("buzzer", "Control Buzzer: buzzer <tone> <times> <duration>"),
        windshell::make_command<cmd_sys_info>("info", "Print system information"),
        windshell::make_command<cmd_flash_test>("flash_test", "Test W25Q64 flash read/write"),
        windshell::make_command<cmd_kv_set>("kv_set", "KV set <key> <value>"),
        windshell::make_command<cmd_kv_get>("kv_get", "KV get <key>"),
        windshell::make_command<cmd_kv_del>("kv_del", "KV del <key>"),
        windshell::make_command<cmd_motor_enable>("motor_enable", "motor_enable <id> (0~5)"),
        windshell::make_command<cmd_motor_disable>("motor_disable", "motor_disable <id> (0~5)"),
        windshell::make_command<cmd_motor_zero>("motor_zero", "motor_zero <id> (0~5)"),
        windshell::make_command<cmd_motor_send_mit>("motor_send_mit", "motor_send_mit <id> <p> <v> <t> <kp> <kd>"),
        windshell::make_command<cmd_motor_torque_test>("motor_torque_test", "motor_torque_test <id> <torque_nm> <duration_ms> <kd>"),
        windshell::make_command<cmd_motor_get>("motor_get", "motor_get <id> (0~5)"),
        windshell::make_command<cmd_gripper_get>("gripper_get", "gripper_get"),
        windshell::make_command<cmd_gripper_send>("gripper_send", "gripper_send <p> <v> <t> <kp> <kd>"),
        windshell::make_command<cmd_arm_switch_mode>("arm_switch_mode", "arm_switch_mode <mode> (1=damp 2=drag 3=pc 4=poweroff)"),
    };

    windshell::DmaRingBuffer __attribute__((section(".RAM_D2"))) g_rb{};
    windshell::Shell shell(CMD_TABLE, hw_uart_print);
}

extern "C" void StartShellTask(void* argument)
{
    /* USER CODE BEGIN StartShellTask */
    g_kvdb = kvdb_service_get();
    if (g_kvdb == nullptr)
    {
        log_err("KVDB not ready in defaultTask");
    }

    log_inf("=========================");
    log_inf(" Windshell Boot Sequence ");
    log_inf("=========================");

    // windshell 需要以 string_view 回调，保留这个桥接
    log_raw("windshell> ", -1);

    g_rb.reset();
    HAL_UART_Receive_DMA(&huart10, g_rb.data(), g_rb.size());

    /* Infinite loop */
    for (;;)
    {
        const auto s_ndtr = __HAL_DMA_GET_COUNTER(huart10.hdmarx);

        g_rb.sync_and_feed(shell, s_ndtr);

        osDelay(60);
    }
    /* USER CODE END StartShellTask */
}
