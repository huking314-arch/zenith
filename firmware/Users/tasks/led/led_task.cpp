#include "led_task.hpp"

#include "cmsis_os2.h"
#include "ws2812.hpp"

extern "C" void StartLedTask(void* argument)
{
    /* USER CODE BEGIN StartLedTask */
    ws2812_init();
    /* Infinite loop */
    for(;;)
    {
        ws2812_set_color(200, 0, 100);
        if (ws2812_update())
        {
            ws2812_wait_ready();
        }
        osDelay(500);
        ws2812_set_color(0, 255, 0);
        if (ws2812_update())
        {
            ws2812_wait_ready();
        }
        osDelay(500);

    }
    /* USER CODE END StartLedTask */
}
