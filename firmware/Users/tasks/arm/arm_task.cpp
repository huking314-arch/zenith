#include "arm_task.hpp"

#include "cmsis_os2.h"
#include "dm_motor.hpp"
#include "fdcan.h"
#include "logging.h"
#include "state.hpp"

extern "C" void StartArmTask(void*)
{
    // Registration only: do not enable the joint, change modes, or send motion frames.
    static motor::DmMotor joint(&hfdcan1, {.can_id = 0x01, .master_id = 0x11});
    if (!motor::MotorBase::initBus(&hfdcan1))
    {
        log_err("Arm: FDCAN1 init failed");
        osThreadExit();
    }

    // Six joints: 6 TX + 6 RX = 12 frames/cycle. At 250 Hz that's 3000 frames/s
    // (~35-40% load on 1 Mbps Classic CAN); at 1 kHz it exceeds bus capacity.
    constexpr uint32_t kControlPeriodMs = 4;
    uint32_t next_tick = osKernelGetTickCount();
    for (;;)
    {
        // Future control: read state::get<CustomControllerState>(), interpolate
        // targets with Hermite, and apply gravity compensation here.
        const auto fb = joint.feedback();
        ArmState snapshot{};
        snapshot.position_rad[0] = fb.position_rad;
        snapshot.speed_rad_s[0] = fb.speed_rad_s;
        snapshot.status[0] = fb.raw_status;
        snapshot.online_mask = joint.isOnline() ? 1U : 0U;
        snapshot.timestamp_ms = HAL_GetTick();
        state::write(snapshot);
        next_tick += kControlPeriodMs;
        osDelayUntil(next_tick);
    }
}
