#include "FreeRTOS.h"
#include "task.h"

// Weak fallbacks for optional task entry points.
// When the real implementation is compiled in, the strong symbol wins.

extern "C" __attribute__((weak)) void StartVofaTask(void* argument)
{
    (void)argument;
    for (;;)
        vTaskDelay(pdMS_TO_TICKS(1000));
}