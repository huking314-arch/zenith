#include "remote_task.hpp"

#include "cmsis_os2.h"
#include "logging.h"
#include "usart.h"
#include "vt_remote.hpp"

extern "C" void StartRemoteTask(void*)
{
    if (!remote::init({.uart = &huart7, .timeout_ms = 500, .stick_deadband = 0.03f}))
    {
        log_err("Remote: UART7 receiver initialization failed");
        osThreadExit();
    }

    uint32_t next_tick = osKernelGetTickCount();
    for (;;)
    {
        remote::poll();
        next_tick += 2;
        osDelayUntil(next_tick);
    }
}
