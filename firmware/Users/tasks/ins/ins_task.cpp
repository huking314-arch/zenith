#include "ins_task.hpp"
#include "cmsis_os2.h"
#include "FreeRTOS.h"
#include "main.h"

#include "bmi088.hpp"
#include "Mahony.hpp"
#include "state.hpp"
#include "logging.h"

#include <atomic>

namespace
{
    constexpr float GYRO_DEADBAND = 0.01f;
    constexpr float MAHONY_KP = 1.5f;
    constexpr float MAHONY_KI = 0.0f;
    constexpr uint16_t PUBLISH_EVERY_N_FRAME = 10;
    constexpr uint32_t STARTUP_ALIGN_DELAY_MS = 100;

    // ---- 静止零偏重标定 ------------------------------------------------------
    // 陀螺零偏只在开机标定一次，之后会随温度漂移（BMI088 典型 0.01~0.05 °/s/°C）。
    // 残差被航向保持当成真实偏差去纠正，就把车"转"起来了。RM 通用做法是：
    // 车静止时重新标定零偏，把温漂一起扣掉。
    // 判"静止"必须足够严：车被航向补偿推着缓慢转动时，陀螺可能只有 0.02 rad/s。
    // 若阈值放得太宽（原来 0.05），重标定会把**真实转动**当成零偏扣掉，
    // 于是估计认为"没在转" → 误差继续累积 → 再推一下，形成自锁的极限环。
    constexpr float STILL_GYRO_RAD_S = 0.01f;   // 0.57°/s 以内才算没在转
    constexpr float STILL_WHEEL_RAD_S = 0.5f;   // 四轮转速都低于此值才算没在动
    constexpr uint32_t STILL_MS_REQUIRED = 2000;   // 连续静止这么久才标定
    constexpr uint32_t RECAL_MIN_INTERVAL_MS = 10000; // 两次标定最小间隔
    constexpr uint32_t TRUST_WHEEL_AFTER_MS = 2000;   // 开机这么久后才相信轮速

    Mahony g_mahony{MAHONY_KP, MAHONY_KI};
    uint32_t g_last_cycles = 0;
    uint16_t g_frame_cnt = 0;
    bool g_aligned = false;
    bool g_dwt_ready = false;

    uint32_t g_still_since_ms = 0;    // 静止计时起点，0 = 未静止
    uint32_t g_last_cal_ms = 0;
    uint32_t g_auto_cal_count = 0;
    std::atomic<bool> g_cal_request{false};

    uint32_t g_boot_ms = 0;

    bool wheelsStill(const ChassisState& ch)
    {
        if (ch.timestamp_ms == 0) return true;      // 底盘还没发布过，按静止处理
        for (const float speed : ch.speed_rad_s)
        {
            if (!(std::fabs(speed) < STILL_WHEEL_RAD_S))    // NaN 也判为"在动"
                return false;
        }
        return true;
    }

    void maybeRecalibrate(const bmi088::ImuData& raw, uint32_t now_ms)
    {
        const bool still =
            g_aligned &&
            std::fabs(raw.gyro[0]) < STILL_GYRO_RAD_S &&
            std::fabs(raw.gyro[1]) < STILL_GYRO_RAD_S &&
            std::fabs(raw.gyro[2]) < STILL_GYRO_RAD_S &&
            (now_ms - g_boot_ms) > TRUST_WHEEL_AFTER_MS &&
            wheelsStill(state::get<ChassisState>());

        if (!still)
        {
            g_still_since_ms = 0;
        }
        else if (g_still_since_ms == 0)
        {
            g_still_since_ms = now_ms;
        }

        const bool manual = g_cal_request.exchange(false, std::memory_order_relaxed);
        const bool auto_due =
            g_still_since_ms != 0 &&
            (now_ms - g_still_since_ms) >= STILL_MS_REQUIRED &&
            (g_last_cal_ms == 0 || (now_ms - g_last_cal_ms) >= RECAL_MIN_INTERVAL_MS);

        if (!manual && !auto_due)
            return;

        if (!still)
        {
            if (manual)
                log_wrn("[ins] imu_cal ignored: chassis is not still");
            return;
        }

        bmi088::calibrate_offset();
        g_last_cal_ms = osKernelGetTickCount();
        // 自动重标定每 ~60 s 才打一行，避免刷日志；手动请求每次都报。
        if (manual || (++g_auto_cal_count % 6) == 0)
            log_inf("[ins] gyro offset recalibrated (still %lu ms)%s",
                    static_cast<unsigned long>(g_last_cal_ms - g_still_since_ms),
                    manual ? " [manual]" : "");
    }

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
    g_boot_ms = osKernelGetTickCount();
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

        // 静止时重标定零偏（每 10 帧判一次，够快也省时间）
        if ((g_frame_cnt & 0x01U) == 0)
            maybeRecalibrate(raw, osKernelGetTickCount());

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

void RequestImuCalibration()
{
    g_cal_request.store(true, std::memory_order_relaxed);
}
