#include "heater_task.hpp"
#include "cmsis_os2.h"
#include "FreeRTOS.h"
#include "main.h"
#include "tim.h"

#include "bmi088.hpp"
#include <one/PID/PidController.hpp>

namespace
{
    constexpr uint32_t HEATER_PERIOD_MS = 200;
    constexpr float TARGET_TEMP = 40.0f;
    constexpr float PID_KP = 15.0f;
    constexpr float PID_KI = 0.5f;
    constexpr float PID_KD = 0.0f;
    constexpr float PID_MAX_OUTPUT = 1200;
    constexpr float PID_INTEGRAL_LIMIT = 500;
    constexpr float TEMP_DEADBAND = 0.5f;

    constexpr one::pid::PidParams PID_CFG{
        .Kp = PID_KP,
        .Ki = PID_KI,
        .Kd = PID_KD,
        .MaxOutput = PID_MAX_OUTPUT,
        .Deadband = TEMP_DEADBAND,
        .IntegralLimit = PID_INTEGRAL_LIMIT,
    };

    one::pid::PidController<one::pid::Positional, float,
                            one::pid::WithIntegralLimit,
                            one::pid::WithDeadband,
                            one::pid::WithOutputLimit> g_pid{PID_CFG};
} // namespace

extern "C" void StartHeaterTask(void* argument)
{
    /* USER CODE BEGIN StartHeaterTask */
    (void)argument;

    // 5s 之后再开始，避免hard fault之后把IMU烧了
    osDelay(5000);

    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_4);

    for (;;)
    {
        const float temp = bmi088::data().temperature;

        float pwm = g_pid.compute<false>(TARGET_TEMP, temp, 0.2f);
        if (pwm < 0.0f) pwm = 0.0f;

        __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_4, static_cast<uint32_t>(pwm));

        osDelay(HEATER_PERIOD_MS);
    }
    /* USER CODE END StartHeaterTask */
}
