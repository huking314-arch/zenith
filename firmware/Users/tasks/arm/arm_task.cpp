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

    for (;;)
    {
        const auto fb = joint.feedback();
        ArmState snapshot{};
        snapshot.position_rad[0] = fb.position_rad;
        snapshot.speed_rad_s[0] = fb.speed_rad_s;
        snapshot.status[0] = fb.raw_status;
        snapshot.online_mask = joint.isOnline() ? 1U : 0U;
        snapshot.timestamp_ms = HAL_GetTick();
        state::write(snapshot);
        osDelay(1);
    }
}
