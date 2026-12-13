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

// VOFA 数据流开关的兜底：编译时没打开 ZENITH_ENABLE_VOFA 时，shell 的
// `vofa imu|power|off` 仍然能链接通过，只是永远拿不到数据。
extern "C" __attribute__((weak)) void VofaSetMode(int)
{
}

extern "C" __attribute__((weak)) int VofaGetMode()
{
    return 0;
}

extern "C" __attribute__((weak)) unsigned int VofaSentFrames()
{
    return 0;
}

extern "C" __attribute__((weak)) unsigned int VofaFailedFrames()
{
    return 0;
}

extern "C" __attribute__((weak)) unsigned int VofaLastResult()
{
    return 0;
}