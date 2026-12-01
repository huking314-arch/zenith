#include "vofa_task.hpp"
#include "cmsis_os2.h"

#include "usbd_cdc_if.h"
#include "state.hpp"

#include <cstring>

extern "C" {
extern USBD_HandleTypeDef hUsbDeviceHS;
}

namespace
{
    constexpr size_t FLT_COUNT = 4;
    constexpr size_t TAIL_SIZE = 4;
    constexpr size_t FRAME_SIZE = FLT_COUNT * sizeof(float) + TAIL_SIZE;
    constexpr uint32_t FRAME_TAIL_WORD = 0x7F800000u;

    alignas(uint32_t) uint8_t g_frame[FRAME_SIZE] __attribute__((section(".RAM_D2")));
} // namespace

extern "C" void StartVofaTask(void* argument)
{
    (void)argument;

    std::memcpy(g_frame + FLT_COUNT * sizeof(float), &FRAME_TAIL_WORD, TAIL_SIZE);

    while (hUsbDeviceHS.pClassData == nullptr)
    {
        osDelay(100);
    }

    for (;;)
    {
        {
            const auto s = state::get<ImuState>();
            const float quat[] = {s.quat.w, s.quat.x, s.quat.y, s.quat.z};
            std::memcpy(g_frame, quat, sizeof(quat));
        }

        // TODO: USB的DMA一直会寄 不得已只能用中断 后期如果有机会可以找找原因(大概率是内部缓冲区放DTCM或者被Cache了)
        if (CDC_Transmit_HS(g_frame, FRAME_SIZE) != USBD_OK)
        {
            osDelay(1);
            continue;
        }

        osDelay(10);
    }
}
