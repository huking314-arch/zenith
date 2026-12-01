#include "chassis_task.hpp"

#include "cmsis_os2.h"
#include "dji_m3508.hpp"
#include "fdcan.h"
#include "logging.h"
#include "state.hpp"

extern "C" void StartChassisTask(void*)
{
    using motor::DjiM3508Motor;
    static DjiM3508Motor wheels[]{
        DjiM3508Motor(&hfdcan2, {.esc_id = 1}),
        DjiM3508Motor(&hfdcan2, {.esc_id = 2}),
        DjiM3508Motor(&hfdcan2, {.esc_id = 3}),
        DjiM3508Motor(&hfdcan2, {.esc_id = 4}),
    };

    // The hardware RX filter covers the IDs registered by all four constructors.
    if (!motor::MotorBase::initBus(&hfdcan2))
    {
        log_err("Chassis: FDCAN2 init failed");
        osThreadExit();
    }

    for (;;)
    {
        const uint32_t next_tick = osKernelGetTickCount() + 1;
        ChassisState snapshot{};
        for (size_t i = 0; i < std::size(wheels); ++i)
        {
            auto& wheel = wheels[i];
            const auto fb = wheel.feedback();
            snapshot.speed_rad_s[i] = fb.speed_rad_s;
            snapshot.current_a[i] = fb.current_a;
            snapshot.error_code[i] = static_cast<uint8_t>(wheel.extendedFeedback().error);
            if (wheel.isOnline())
                snapshot.online_mask |= 1U << i;

            // Wheels start disabled. Once explicitly enabled by a future controller,
            // pass mecanum IK targets to setSpeedRadPerSec(), then updateVelocityControl(0.001f),
            // or stage a current directly with setCurrentA().
            wheel.setCurrentA(0.0f);
        }
        snapshot.timestamp_ms = HAL_GetTick();
        state::write(snapshot);
        DjiM3508Motor::flushBus(&hfdcan2);
        osDelayUntil(next_tick);
    }
}
