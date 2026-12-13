// 底盘故障监控实现：ESC 掉线 / 电机错误 / 过温 / bus-off / 遥控断线。
// 从 chassis_task.cpp 拆出，逻辑保持不变。

#include "chassis_fault.hpp"
#include "chassis_cmd.hpp"
#include "chassis_def.hpp"
#include "cmd_queue.hpp"
#include "cmsis_os2.h"
#include "dji_m3508.hpp"
#include "fdcan.h"
#include "island.hpp"
#include "logging.h"
#include "state.hpp"
#include <cstdio>

namespace chassis_fault
{
    namespace
    {
        /// 从故障编码出可读的描述字符串（写进 snapshot 前组装日志用）
        void appendFlags(char* out, std::size_t cap, std::uint8_t flags, std::uint8_t wheels)
        {
            char* p = out;
            const char* end = out + cap;
            auto append = [&](const char* fmt, auto... args) {
                const int n = std::snprintf(p, static_cast<std::size_t>(end - p), fmt, args...);
                if (n > 0 && p + n < end)
                    p += n;
            };
            *p = '\0';
            append("FAULT:");
            for (unsigned i = 0; i < 4; ++i)
                if (wheels & (1u << i))
                    append(" ESC%u", i + 1);
            if (flags & kFaultMotorError)  append(" motor-error");
            if (flags & kFaultOverTemp)    append(" over-temp");
            if (flags & kFaultBusOff)      append(" bus-off");
            if (flags & kFaultRemoteLost)  append(" remote-lost");
            append(" (motors disabled)");
        }
    }

    bool step(FaultMonitor& monitor,
              motor::DjiM3508Motor (&wheels)[4],
              ChassisState& snapshot,
              std::uint32_t now_ms)
    {
        static std::uint32_t next_bus_diag_ms = 0;
        static bool ever_seen[4]{};
        static bool was_online[4]{};   // 上一周期的在线状态，用于立即打印掉线/恢复

        std::uint8_t flags = 0;
        std::uint8_t wheel_mask = 0;

        for (std::size_t i = 0; i < std::size(wheels); ++i)
        {
            auto& wheel = wheels[i];
            const bool online = wheel.isOnline(chassis_def::kOfflineTimeoutMs);

            // 掉线/恢复立即打印（不等 FAULT_SAFE 的 1 秒节流），
            // 这样操作者在 WindShell 里能马上看到是哪个 ESC 掉了。
            if (online != was_online[i])
            {
                was_online[i] = online;
                if (online)
                    log_inf("[chassis] ESC%u back online", i + 1);
                else
                    log_wrn("[chassis] ESC%u OFFLINE (>%u ms no feedback)", i + 1,
                            static_cast<unsigned>(chassis_def::kOfflineTimeoutMs));
            }

            if (online && !ever_seen[i])
            {
                ever_seen[i] = true;
                log_inf("[chassis] ESC%u online, drop-out monitoring armed", i + 1);
            }

            if (!online)
            {
                if (chassis_def::kOnlyMonitorSeenWheels && !ever_seen[i])
                    continue;
                flags |= kFaultWheelLost;
                wheel_mask |= static_cast<std::uint8_t>(1U << i);
                continue;
            }

            const auto ext = wheel.extendedFeedback();
            if (ext.error != motor::C620Error::Ok)
            {
                flags |= kFaultMotorError;
                wheel_mask |= static_cast<std::uint8_t>(1U << i);
            }
            if (static_cast<float>(ext.temperature_c) > chassis_def::kMaxTemperatureC)
            {
                flags |= kFaultOverTemp;
                wheel_mask |= static_cast<std::uint8_t>(1U << i);
            }
        }

        if (static_cast<std::int32_t>(now_ms - next_bus_diag_ms) >= 0)
        {
            const auto diag = motor::MotorBase::snapshotCanBusDiag(&hfdcan2);
            if (diag.bus_off > 0 || diag.tx_error_cnt > 96 || diag.rx_error_cnt > 96)
                flags |= kFaultBusOff;

            static std::uint32_t bus_off_since_ms = 0;
            static std::uint32_t last_restart_ms = 0;
            if (diag.bus_off > 0)
            {
                if (bus_off_since_ms == 0)
                    bus_off_since_ms = now_ms;
                const bool over =
                    (now_ms - bus_off_since_ms) >= chassis_def::kBusOffRestartMs;
                const bool cooled =
                    last_restart_ms == 0 ||
                    (now_ms - last_restart_ms) >= chassis_def::kBusOffRestartCooldownMs;
                if (over && cooled)
                {
                    log_wrn("[chassis] FDCAN2 bus-off for %u ms, restarting controller",
                            static_cast<unsigned>(now_ms - bus_off_since_ms));
                    HAL_FDCAN_Stop(&hfdcan2);
                    HAL_FDCAN_Start(&hfdcan2);
                    // 重启后必须重新等待，否则立刻 500 Hz 猛发又会撞回 bus-off。
                    // 连续重启会指数退避（1x/2x/4x/8x），防止电调根本没上电时打转。
                    const auto guard = motor::MotorBase::armTxGuardAfterRestart(
                        &hfdcan2, chassis_def::kCanStartupGuardMs);
                    log_wrn("[chassis] FDCAN2 tx guard %u ms before resuming",
                            static_cast<unsigned>(guard));
                    last_restart_ms = now_ms;
                    bus_off_since_ms = 0;
                }
            }
            else
            {
                if (bus_off_since_ms != 0)
                    log_inf("[chassis] FDCAN2 bus-off cleared after %u ms",
                            static_cast<unsigned>(now_ms - bus_off_since_ms));
                bus_off_since_ms = 0;
            }

            next_bus_diag_ms = now_ms + chassis_def::kBusDiagPeriodMs;
        }

        if constexpr (chassis_def::kFaultOnRemoteLoss)
        {
            if (!state::get<RemoteState>().online)
                flags |= kFaultRemoteLost;
        }

        static std::uint32_t task_start_ms = 0;
        static bool grace_logged = false;
        if (task_start_ms == 0)
            task_start_ms = now_ms;
        if ((now_ms - task_start_ms) < chassis_def::kFaultGraceMs)
        {
            flags = 0;
            wheel_mask = 0;
        }
        else if (!grace_logged)
        {
            grace_logged = true;
            log_inf("[chassis] fault monitoring armed after %u ms grace",
                    static_cast<unsigned>(chassis_def::kFaultGraceMs));
        }

        monitor.flags = flags;
        if (flags != 0)
            monitor.wheels = wheel_mask;

        if (flags != 0)
        {
            const bool was_active = monitor.active;
            monitor.active = true;
            monitor.healthy_since = 0;
            monitor.healthy_ms = 0;

            for (auto& wheel : wheels)
                wheel.disable();
            for (std::size_t i = 0; i < std::size(wheels); ++i)
                snapshot.target_speed_rad_s[i] = 0.0f;

            // 日志照常打，但 `buzzer off` 之后不再蜂鸣（保护动作不受影响）
            if (chassis_cmd::alarmSound() &&
                (was_active == false ||
                 (now_ms - monitor.last_alarm_ms) >= chassis_def::kAlarmPeriodMs))
            {
                const AlarmPattern pattern = alarmFor(flags, monitor.wheels);
                chassis_cmd::noteAlarmSource(1);
                (void)cmd::push(BuzzerCmd{
                    .tone = pattern.tone, .times = pattern.times,
                    .duration = pattern.duration});
                // 节流的是“尝试发出报警”，不是队列入队成功。队列满时若
                // 不更新时间戳，下一周期会重复 push，队列恢复后形成爆音。
                monitor.last_alarm_ms = now_ms;

                char detail[128];
                appendFlags(detail, sizeof(detail), flags, monitor.wheels);
                log_wrn("[chassis] %s", detail);
            }

            if (!was_active)
            {
                monitor.led_on = true;
                monitor.last_led_ms = now_ms;
                state::write(LedState{true, 255, 0, 0});
                logFaultEdge("FAULT_SAFE entered", monitor, wheels);
            }
            else if ((now_ms - monitor.last_led_ms) >= chassis_def::kFaultLedBlinkMs)
            {
                monitor.last_led_ms = now_ms;
                monitor.led_on = !monitor.led_on;
                state::write(LedState{true, static_cast<std::uint8_t>(monitor.led_on ? 255 : 0),
                                      0, 0});
            }

            snapshot.fault_flags = flags;
            snapshot.fault_wheels = wheel_mask;
            snapshot.fault_active = true;
            snapshot.fault_healthy_ms = 0;
            snapshot.timestamp_ms = now_ms;
            state::write(snapshot);
            return true;   // 故障激活 → 调用方 stopAll + flush + continue
        }

        if (monitor.active)
        {
            if (monitor.healthy_since == 0)
                monitor.healthy_since = now_ms;
            monitor.healthy_ms = now_ms - monitor.healthy_since;

            if (monitor.healthy_ms >= chassis_def::kRecoverStableMs)
            {
                monitor.active = false;
                monitor.healthy_since = 0;
                monitor.wheels = 0;
                log_wrn("[chassis] FAULT_SAFE cleared after %u ms healthy; commands start from zero",
                        static_cast<unsigned>(monitor.healthy_ms));
                state::write(LedState{false, 0, 0, 0});
                for (std::size_t i = 0; i < std::size(wheels); ++i)
                    snapshot.target_speed_rad_s[i] = 0.0f;
                // 恢复完成 → 正常路径（返回 false），下一周期可接受驱动指令
            }
            else
            {
                for (auto& wheel : wheels)
                    wheel.disable();
                snapshot.fault_flags = 0;
                snapshot.fault_wheels = monitor.wheels;
                snapshot.fault_active = true;
                snapshot.fault_healthy_ms = monitor.healthy_ms;
                snapshot.timestamp_ms = now_ms;
                state::write(snapshot);
                return true;   // 恢复观察期 → 仍然锁死
            }
        }

        snapshot.fault_flags = 0;
        snapshot.fault_wheels = 0;
        snapshot.fault_active = false;
        snapshot.fault_healthy_ms = 0;
        return false;
    }
} // namespace chassis_fault
