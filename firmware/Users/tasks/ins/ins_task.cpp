#include "ins_task.hpp"
#include "cmsis_os2.h"
#include "FreeRTOS.h"
#include "main.h"

#include "bmi088.hpp"
#include "Mahony.hpp"
#include "state.hpp"

namespace
{
    constexpr float GYRO_DEADBAND = 0.01f;
    constexpr float MAHONY_KP = 1.5f;
    constexpr float MAHONY_KI = 0.0f;
    constexpr uint16_t PUBLISH_EVERY_N_FRAME = 10;
    constexpr uint32_t STARTUP_ALIGN_DELAY_MS = 100;

    Mahony g_mahony{MAHONY_KP, MAHONY_KI};
    uint32_t g_last_cycles = 0;
    uint16_t g_frame_cnt = 0;
    bool g_aligned = false;
    bool g_dwt_ready = false;

    uint32_t get_cycles()
    {
        if (!g_dwt_ready)
        {
            CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
            DWT->CYCCNT = 0;
            DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
            g_dwt_ready = true;
        }
        return DWT->CYCCNT;
    }

    void align_mahony_to_gravity(const float ax, const float ay, const float az)
    {
        const float norm = std::sqrt(ax * ax + ay * ay + az * az);
        if (norm < 1e-4f)
            return;
        const float nax = ax / norm;
        const float nay = ay / norm;
        const float naz = az / norm;

        const float roll = std::atan2(nay, naz);
        const float pitch = std::atan2(-nax, std::sqrt(nay * nay + naz * naz));

        const float cp = std::cos(pitch * 0.5f), sp = std::sin(pitch * 0.5f);
        const float cr = std::cos(roll * 0.5f), sr = std::sin(roll * 0.5f);

        // yaw=0 => cos(0)=1, sin(0)=0, quaternion 化简
        g_mahony.q[0] = cr * cp;
        g_mahony.q[1] = sr * cp;
        g_mahony.q[2] = cr * sp;
        g_mahony.q[3] = -sr * sp;

        g_aligned = true;
    }
} // namespace

extern "C" void StartInsTask(void* argument)
{
    /* USER CODE BEGIN StartInsTask */
    (void)argument;

    bmi088::init(true);
    const float inv_sys_clock = 1.0f / static_cast<float>(SystemCoreClock);
    g_last_cycles = get_cycles();
    osDelay(pdMS_TO_TICKS(STARTUP_ALIGN_DELAY_MS));

    for (;;)
    {
        bmi088::read();
        const auto& raw = bmi088::data();

        const uint32_t now = get_cycles();
        float dt = static_cast<float>(now - g_last_cycles) * inv_sys_clock;
        g_last_cycles = now;
        if (dt <= 0.0f || dt > 0.1f)
            dt = 0.001f;

        [[unlikely]]if (!g_aligned)
        {
            if (raw.accel[0] != 0.0f || raw.accel[1] != 0.0f || raw.accel[2] != 0.0f)
                align_mahony_to_gravity(raw.accel[0], raw.accel[1], raw.accel[2]);
        }

        float gx = raw.gyro[0], gy = raw.gyro[1], gz = raw.gyro[2];
        if (std::abs(gx) < GYRO_DEADBAND) gx = 0.0f;
        if (std::abs(gy) < GYRO_DEADBAND) gy = 0.0f;
        if (std::abs(gz) < GYRO_DEADBAND) gz = 0.0f;

        g_mahony.update(gx, gy, gz, raw.accel[0], raw.accel[1], raw.accel[2], dt);

        if (++g_frame_cnt < PUBLISH_EVERY_N_FRAME)
        {
            osDelay(1);
            continue;
        }
        g_frame_cnt = 0;

        ImuState s{};
        s.accel = {raw.accel[0], raw.accel[1], raw.accel[2]};
        s.gyro = {raw.gyro[0], raw.gyro[1], raw.gyro[2]};
        s.quat = {g_mahony.q[0], g_mahony.q[1], g_mahony.q[2], g_mahony.q[3]};

        float pitch{}, roll{}, yaw{};
        g_mahony.getEulerAngle(pitch, roll, yaw);
        s.euler_angle = {pitch, roll, yaw};

        state::write(s);

        osDelay(1);
    }
    /* USER CODE END StartInsTask */
}
