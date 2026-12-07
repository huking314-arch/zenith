#include "led_task.hpp"

#include "cmsis_os2.h"
#include "main.h" // CMSIS core intrinsics used by SeqBuf (__get_IPSR)
#include "state.hpp"
#include "ws2812.hpp"

extern "C" void StartLedTask(void* argument)
{
    /* USER CODE BEGIN StartLedTask */
    ws2812_init();
    state::write(LedState{false, 0, 0, 0});

    // Default pattern: magenta / green, 500 ms each. The shell publishes a
    // LedState; while it requests a manual colour the blinking stops and that
    // colour is refreshed instead. This task is the only writer of SPI6.
    for(;;)
    {
        const auto led = state::get<LedState>();
        if (led.manual)
        {
            ws2812_set_color(led.r, led.g, led.b);
            if (ws2812_update())
            {
                ws2812_wait_ready();
            }
            osDelay(200);
            continue;
        }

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
