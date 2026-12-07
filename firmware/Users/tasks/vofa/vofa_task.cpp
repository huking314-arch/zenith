#include "vofa_task.hpp"
#include "cmsis_os2.h"

#include "usbd_cdc_if.h"
#include "state.hpp"

#include <cmath>
#include <cstring>

extern "C" {
extern USBD_HandleTypeDef hUsbDeviceHS;
}

// JustFloat 协议：N 个 float 小端 + 帧尾 0x00 0x00 0x80 0x7F）
//
//   ch0  pitch      (°)
//   ch1  roll       (°)
//   ch2  yaw        (°)
//   ch3  gyro.x     (°/s)
//   ch4  gyro.y     (°/s)
//   ch5  gyro.z     (°/s)
//   ch6  accel.x    (m/s²)
//   ch7  accel.y    (m/s²)
//   ch8  accel.z    (m/s²)
//   ch9  帧计数      —        ← 单调递增，用来确认 USB 没有丢帧/卡死
namespace
{
    constexpr size_t CHANNEL_COUNT = 10;
    constexpr size_t TAIL_SIZE = 4;
    constexpr size_t FRAME_SIZE = CHANNEL_COUNT * sizeof(float) + TAIL_SIZE;

    // JustFloat 帧尾：+Inf 的 IEEE754 表示。
    constexpr uint32_t FRAME_TAIL_WORD = 0x7F800000u;
    constexpr float kRadToDeg = 57.29577951308232f;
    constexpr uint32_t kPeriodMs = 10;
    alignas(32) uint8_t g_frame[FRAME_SIZE] __attribute__((section(".RAM_D2")));

    // 累加帧号，浮点可精确表示到 2^24（约 46 小时 @100 Hz），足够一次联调。
    float g_frame_index = 0.0f;

    void writeChannel(const size_t index, const float value)
    {
        std::memcpy(g_frame + index * sizeof(float), &value, sizeof(float));
    }
} // namespace

extern "C" void StartVofaTask(void* argument)
{
    (void)argument;

    std::memcpy(g_frame + CHANNEL_COUNT * sizeof(float), &FRAME_TAIL_WORD, TAIL_SIZE);


    while (hUsbDeviceHS.pClassData == nullptr)
    {
        osDelay(100);
    }

    for (;;)
    {
        const auto s = state::get<ImuState>();

        writeChannel(0, s.euler_angle.pitch * kRadToDeg);
        writeChannel(1, s.euler_angle.roll * kRadToDeg);
        writeChannel(2, s.euler_angle.yaw * kRadToDeg);
        writeChannel(3, s.gyro.x * kRadToDeg);
        writeChannel(4, s.gyro.y * kRadToDeg);
        writeChannel(5, s.gyro.z * kRadToDeg);
        writeChannel(6, s.accel.x);
        writeChannel(7, s.accel.y);
        writeChannel(8, s.accel.z);
        writeChannel(9, g_frame_index);


        if (CDC_Transmit_HS(g_frame, FRAME_SIZE) == USBD_OK)
        {
            g_frame_index += 1.0f;
        }

        osDelay(kPeriodMs);
    }
}
