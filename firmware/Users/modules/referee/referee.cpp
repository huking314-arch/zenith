#include "referee.hpp"
#include "referee_status_ui.hpp"

#include "logging.h"
#include "state.hpp"
#include "usart.h"

#include <RPL/Parser.hpp>
#include <RPL/Packets/RoboMaster/PowerHeatData.hpp>
#include <RPL/Packets/RoboMaster/RobotStatus.hpp>

#include <algorithm>
#include <atomic>
#include <cstring>

extern "C" {
extern UART_HandleTypeDef huart1;
}

namespace referee
{
    namespace
    {
        // ---- 缓冲区 ----------------------------------------------------------
        constexpr std::uint16_t kRxSize = 256;
        alignas(32) std::uint8_t g_rx[kRxSize] __attribute__((section(".RAM_D2")));

        // 单生产者（USART1 空闲中断）/ 单消费者（poll）环形缓冲。
        // 解析放在任务里做：RPL 解析器不重入，不能在中断里跑。
        constexpr std::uint16_t kRingSize = 512;
        alignas(32) std::uint8_t g_ring[kRingSize] __attribute__((section(".RAM_D2")));
        std::atomic<std::uint16_t> g_head{0};   // 中断写
        std::atomic<std::uint16_t> g_tail{0};   // poll 读

        std::atomic<std::uint32_t> g_rx_bytes{0};
        std::atomic<std::uint32_t> g_rx_bursts{0};
        std::atomic<std::uint32_t> g_ring_overflow{0};
        std::atomic<std::uint32_t> g_push_errors{0};
        std::atomic<std::uint32_t> g_last_rx_ms{0};
        std::atomic<bool>          g_started{false};

        // ---- RPL 解析器 ------------------------------------------------------
        using RobotStatusPacket = RobotStatus;
        using PowerHeatPacket   = PowerHeatData;
        RPL::Deserializer<RobotStatusPacket, PowerHeatPacket> g_des{};
        RPL::Parser<RobotStatusPacket, PowerHeatPacket> g_parser{g_des};
        // 解析器内部环形缓冲按最大帧长 4 倍分配，一次喂太多会被整批拒绝
        constexpr std::size_t kFeedChunk = 64;

        // ---- 最新解析结果 ----------------------------------------------------
        std::atomic<std::uint32_t> g_rs_frames{0};
        std::atomic<std::uint32_t> g_ph_frames{0};
        std::atomic<std::uint32_t> g_rs_last_ms{0};
        std::atomic<std::uint32_t> g_ph_last_ms{0};

        struct Snapshot
        {
            std::uint8_t  robot_id{};
            std::uint8_t  robot_level{};
            std::uint16_t current_hp{};
            std::uint16_t maximum_hp{};
            std::uint16_t chassis_power_limit_w{};
            std::uint8_t  chassis_output_on{};
            float         chassis_voltage_v{};
            float         chassis_current_a{};
            float         chassis_power_w{};
            std::uint16_t buffer_energy_j{};
        };
        Snapshot g_snap{};

        void pushBytes(const std::uint8_t* data, std::uint16_t size)
        {
            std::uint16_t head = g_head.load(std::memory_order_relaxed);
            for (std::uint16_t i = 0; i < size; ++i)
            {
                const std::uint16_t next = static_cast<std::uint16_t>((head + 1U) % kRingSize);
                if (next == g_tail.load(std::memory_order_acquire))
                {
                    g_ring_overflow.fetch_add(1U, std::memory_order_relaxed);
                    break;
                }
                g_ring[head] = data[i];
                head = next;
            }
            g_head.store(head, std::memory_order_release);
        }

        void restartRx()
        {
            (void)HAL_UARTEx_ReceiveToIdle_DMA(&huart1, g_rx, kRxSize);
        }
    } // namespace

    bool init()
    {
        if (g_started.exchange(true, std::memory_order_relaxed))
            return true;
        restartRx();
        referee_status_ui::init();
        referee_status_ui::setEnabled(true);
        log_inf("[referee] USART1 listening @115200 (PM02 User port)");
        return true;
    }

    // 中断上下文：只做拷贝与计数，解析留给 poll()
    void onBurst(std::uint16_t size)
    {
        if (size > 0U && size <= kRxSize)
        {
            pushBytes(g_rx, size);
            g_rx_bytes.fetch_add(size, std::memory_order_relaxed);
            g_rx_bursts.fetch_add(1U, std::memory_order_relaxed);
            g_last_rx_ms.store(HAL_GetTick(), std::memory_order_relaxed);
        }
        restartRx();   // 每批都要重新挂起接收
    }

    void poll()
    {
        if (!g_started.load(std::memory_order_relaxed))
            return;

        // 0) 接收看门狗：超过 1 s 一个字节都没收到，才重新挂起 DMA 接收。
        //    不能看 huart1.RxState —— 本 HAL 版本里 ReceiveToIdle 进行中它仍是
        //    READY，按状态判断会导致每 100 ms 把正常的接收打断一次。
        {
            static std::uint32_t s_wd_ms = 0;
            const std::uint32_t wd_now = HAL_GetTick();
            if (s_wd_ms == 0U || (wd_now - s_wd_ms) >= 1000U)
            {
                s_wd_ms = wd_now;
                const std::uint32_t last = g_last_rx_ms.load(std::memory_order_relaxed);
                if (last == 0U || (wd_now - last) > 1000U)
                    restartRx();
            }
        }

        // 1) 把环形缓冲里的字节分批喂给解析器
        static std::uint8_t batch[kFeedChunk];
        for (;;)
        {
            std::uint16_t tail = g_tail.load(std::memory_order_relaxed);
            const std::uint16_t head = g_head.load(std::memory_order_acquire);
            if (tail == head)
                break;

            std::size_t n = 0;
            while (n < kFeedChunk && tail != head)
            {
                batch[n++] = g_ring[tail];
                tail = static_cast<std::uint16_t>((tail + 1U) % kRingSize);
            }
            g_tail.store(tail, std::memory_order_release);

            const auto rs_before = g_des.write_count<RobotStatusPacket>();
            const auto ph_before = g_des.write_count<PowerHeatPacket>();
            if (!g_parser.push_data(batch, n))
                g_push_errors.fetch_add(1U, std::memory_order_relaxed);

            if (g_des.write_count<RobotStatusPacket>() != rs_before)
            {
                const auto& pkt = g_des.get<RobotStatusPacket>();
                g_snap.robot_id              = pkt.robot_id;
                g_snap.robot_level           = pkt.robot_level;
                g_snap.current_hp            = pkt.current_hp;
                g_snap.maximum_hp            = pkt.maximum_hp;
                g_snap.chassis_power_limit_w = pkt.chassis_power_limit;
                g_snap.chassis_output_on     = pkt.power_management_chassis_output;
                g_rs_frames.fetch_add(1U, std::memory_order_relaxed);
                g_rs_last_ms.store(HAL_GetTick(), std::memory_order_relaxed);
            }
            if (g_des.write_count<PowerHeatPacket>() != ph_before)
            {
                const auto& pkt = g_des.get<PowerHeatPacket>();
                // RPL 把这三个字段命名成 reserved_*，按官方 0x0202 协议它们是：
                //   reserved_0 -> 底盘电压 (mV)
                //   reserved_1 -> 底盘电流 (mA)
                //   reserved_2 -> 底盘功率 (W, float)
                g_snap.chassis_voltage_v = static_cast<float>(pkt.reserved_0) * 0.001f;
                g_snap.chassis_current_a = static_cast<float>(pkt.reserved_1) * 0.001f;
                g_snap.chassis_power_w   = pkt.reserved_2;
                g_snap.buffer_energy_j   = pkt.buffer_energy;
                g_ph_frames.fetch_add(1U, std::memory_order_relaxed);
                g_ph_last_ms.store(HAL_GetTick(), std::memory_order_relaxed);
            }
        }

        // 2) 发布状态（只在有改动或需要刷新时写；这里每周期写，开销可忽略）
        const std::uint32_t now = HAL_GetTick();
        const std::uint32_t rs_last = g_rs_last_ms.load(std::memory_order_relaxed);
        const std::uint32_t ph_last = g_ph_last_ms.load(std::memory_order_relaxed);

        RefereeState st{};
        st.online                = g_started.load(std::memory_order_relaxed) &&
                                   rs_last != 0U && (now - rs_last) < 1000U;
        st.robot_id              = g_snap.robot_id;
        st.robot_level           = g_snap.robot_level;
        st.current_hp            = g_snap.current_hp;
        st.maximum_hp            = g_snap.maximum_hp;
        st.chassis_power_limit_w = g_snap.chassis_power_limit_w;
        st.chassis_output_on     = g_snap.chassis_output_on;
        st.chassis_voltage_v     = g_snap.chassis_voltage_v;
        st.chassis_current_a     = g_snap.chassis_current_a;
        st.chassis_power_w       = g_snap.chassis_power_w;
        st.buffer_energy_j       = g_snap.buffer_energy_j;
        st.rx_bytes              = g_rx_bytes.load(std::memory_order_relaxed);
        st.rx_bursts             = g_rx_bursts.load(std::memory_order_relaxed);
        st.robot_status_frames   = g_rs_frames.load(std::memory_order_relaxed);
        st.power_heat_frames     = g_ph_frames.load(std::memory_order_relaxed);
        st.ring_overflow         = g_ring_overflow.load(std::memory_order_relaxed);
        st.push_errors           = g_push_errors.load(std::memory_order_relaxed);
        st.robot_status_age_ms   = (rs_last == 0U) ? 0U : (now - rs_last);
        st.power_heat_age_ms     = (ph_last == 0U) ? 0U : (now - ph_last);
        state::write(st);
        referee_status_ui::tick(now);
    }
} // namespace referee

// USART1 的 DMA 空闲事件回调（HAL 里是 weak，这里覆盖）
extern "C" void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef* huart, std::uint16_t Size)
{
    if (huart->Instance != USART1)
        return;
    referee::onBurst(Size);
}
