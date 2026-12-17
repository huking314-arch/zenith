#include "supercap.hpp"

#include "dji_m3508.hpp"
#include "logging.h"
#include "state.hpp"
#include "power_outer.hpp"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstring>

namespace supercap
{
    namespace
    {
        constexpr std::uint32_t kCtrlId = 0x001; // 控制帧
        constexpr std::uint32_t kFbId   = 0x100; // 反馈帧
        constexpr std::uint32_t kTxDiv  = 5;     // 500 Hz / 5 = 100 Hz
        // 本队真实底盘功率上限：50 W。裁判系统在测试模式下可能下发更高的值
        // （实测下发过 80 W），这里**不采纳**，默认就按 50 W 走。
        constexpr std::uint8_t  kDefaultLimitW = 50;


        struct Feedback
        {
            std::uint8_t  available;
            std::uint8_t  status_code;
            std::uint8_t  energy_pct;
            bool energy_hold;
            std::uint16_t motor_power_w;
            float         vbat_v;
            std::uint8_t  chassis_power_w;
            std::uint8_t  raw[8];
        };

        SeqBuf<Feedback>            g_fb{};
        std::atomic<std::uint32_t>  g_last_rx_ms{0};
        std::atomic<std::uint32_t>  g_rx_count{0};
        std::atomic<std::uint32_t>  g_tx_count{0};
        std::atomic<bool>           g_enable{true};
        std::atomic<std::uint8_t>   g_limit_w{kDefaultLimitW};
        std::atomic<bool>           g_alarm{true};
        // SC4：MCU 侧功率限制器目标（W）。与 DATA[2] 分离，不能混用。
        // 默认 50 W（= 本队裁判上限），chassis_task 每周期写入。
        std::atomic<float>          g_p_target_w{50.0f};
    // SC4 自动模式：P_target = DATA[2] + 有效加速量
    std::atomic<bool>           g_auto{true};
    // SC8 档位：false = 常规档（自动 50+50 → 100 W，功率闭环 ON），
    //              true = 加速档（手动 300 W ≈ 196 W，开环）。
    // 常规档同样使用 50 W 加速量，所以 boost 默认开着、加速量默认 50 W。
    std::atomic<bool>           g_boost_on{true};
    std::atomic<float>          g_boost_w{50.0f};
    std::atomic<bool>           g_fast_gear{false};
    std::atomic<bool>           g_referee_online{true};
    std::atomic<float>          g_buffer_energy_j{-1.0f};
        // 通信质量诊断：帧间隔的最大值、以及"间隔超过 200 ms"的次数（掉线事件计数）
        std::atomic<std::uint32_t>  g_max_gap_ms{0};
        std::atomic<std::uint32_t>  g_loss_count{0};
        constexpr std::uint32_t     kGapLossMs = 200;

        // ISR 上下文：只解析和保存，不做任何阻塞/打印/分配
        void onCanRx(void* /*context*/, const std::uint8_t* data, std::uint32_t len)
        {
            if (!data || len < 6U)
                return;

            Feedback f{};
            const auto copy_len = (len < 8U) ? len : 8U;
            std::memcpy(f.raw, data, copy_len);

            // 手册 0x100 字段表：
            //   [0] 可用标志  [1] 状态标志  [2] 电容组能量 0..100%
            //   [3] 电机功率 W（发送时 ÷2，读时 <<1）  [4] 电池电压 ×10  [5] Chassis 功率 W
            f.available       = data[0] ? 1U : 0U;
            f.status_code     = data[1];
            f.energy_pct      = data[2];
            f.motor_power_w   = static_cast<std::uint16_t>(
                static_cast<std::uint16_t>(data[3]) << 1U);
            f.vbat_v          = static_cast<float>(data[4]) / 10.0f;
            f.chassis_power_w = data[5];

            const auto now_ms  = HAL_GetTick();
            const auto prev_ms = g_last_rx_ms.exchange(now_ms, std::memory_order_relaxed);
            if (prev_ms != 0U)
            {
                const auto gap = now_ms - prev_ms;
                if (gap > g_max_gap_ms.load(std::memory_order_relaxed))
                    g_max_gap_ms.store(gap, std::memory_order_relaxed);
                if (gap > kGapLossMs)
                    g_loss_count.fetch_add(1U, std::memory_order_relaxed);
            }
            g_rx_count.fetch_add(1U, std::memory_order_relaxed);
            // This callback is the only writer. Publish the latch with the sample.
            static bool held = false;
            held = safety::nextHold(held, f.energy_pct, f.available != 0U);
            f.energy_hold = held;
            g_fb.manipulate([&f](Feedback& slot) { slot = f; });
        }

        void publish(std::uint32_t /*now_ms*/)
        {
            const auto fb     = g_fb.read();
            const auto last   = g_last_rx_ms.load(std::memory_order_relaxed);
            // 时间戳由 ISR 用 HAL_GetTick() 写入，这里必须用同一时钟域比较，
            // 不能拿 osKernelGetTickCount()（从调度器启动算起，差一个常数偏移）。
            const auto now_ms = HAL_GetTick();

            SuperCapState st{};
            st.online           = (last != 0U) && ((now_ms - last) < 200U);
            // 可用状态不能在链路掉线后继续沿用旧反馈，避免 Shell 显示
            // OFFLINE 但 available=1。
            st.available        = st.online && (fb.available != 0U);
            st.energy_hold      = fb.energy_hold;
            st.status_code      = fb.status_code;
            st.energy_pct       = fb.energy_pct;
            st.motor_power_w    = fb.motor_power_w;
            st.vbat_v           = fb.vbat_v;
            st.chassis_power_w  = fb.chassis_power_w;
            st.last_rx_ms       = last;
            st.rx_count         = g_rx_count.load(std::memory_order_relaxed);
            st.tx_count         = g_tx_count.load(std::memory_order_relaxed);
            st.max_gap_ms       = g_max_gap_ms.load(std::memory_order_relaxed);
            st.loss_count       = g_loss_count.load(std::memory_order_relaxed);
            st.tx_enable        = g_enable.load(std::memory_order_relaxed) ? 1U : 0U;
            st.tx_power_limit_w = g_limit_w.load(std::memory_order_relaxed);
            std::memcpy(st.raw.data(), fb.raw, st.raw.size());
            state::write(st);
        }

        void send()
        {
            std::uint8_t data[8]{};
            data[0] = g_enable.load(std::memory_order_relaxed) ? 1U : 0U;
            // 恒为底盘功率上限（常量），不是功率环的输出
            data[2] = g_limit_w.load(std::memory_order_relaxed);
            if (motor::MotorBase::sendClassicFrame(&hfdcan2, kCtrlId, data, sizeof(data)))
                g_tx_count.fetch_add(1U, std::memory_order_relaxed);
        }
    } // namespace

    bool init()
    {
        if (!motor::MotorBase::registerRxCallback(&hfdcan2, kFbId, &onCanRx, nullptr))
        {
            log_err("[supercap] 0x100 register failed (must run before initBus)");
            return false;
        }
        SuperCapState st{};
        st.tx_power_limit_w = kDefaultLimitW;
        state::write(st);
        log_inf("[supercap] listening 0x100, ctrl 0x001 @100 Hz (limit %u W)",
                static_cast<unsigned>(kDefaultLimitW));
        return true;
    }

    void poll(std::uint32_t now_ms)
    {

        static std::uint32_t s_div = 0;
        if (++s_div >= kTxDiv)
        {
            s_div = 0;
            send();
        }
        publish(now_ms);
    }

    bool isOnline(std::uint32_t timeout_ms)
    {
        const auto last = g_last_rx_ms.load(std::memory_order_relaxed);
        const auto now  = HAL_GetTick();   // 与 ISR 写时间戳同一时钟域
        return (last != 0U) && ((now - last) < timeout_ms);
    }

    void setCommand(bool enable, std::uint8_t power_limit_w)
    {
        setPowerLimit(power_limit_w);
        setEnable(enable);
    }

    void setEnable(bool enable)
    {
        g_enable.store(enable, std::memory_order_relaxed);
    }

    void setPowerLimit(std::uint8_t power_limit_w)
    {
        g_limit_w.store(power_limit_w, std::memory_order_relaxed);
    }

    bool enabled()
    {
        return g_enable.load(std::memory_order_relaxed);
    }

    std::uint8_t powerLimit()
    {
        return g_limit_w.load(std::memory_order_relaxed);
    }

    void setAlarm(bool on)
    {
        g_alarm.store(on, std::memory_order_relaxed);
    }

    bool alarmEnabled()
    {
        return g_alarm.load(std::memory_order_relaxed);
    }

    bool everSeen()
    {
        return g_rx_count.load(std::memory_order_relaxed) > 0U;
    }

    void setPTarget(float p_target_w)
    {
        g_p_target_w.store(p_target_w, std::memory_order_relaxed);
    }

    float pTarget()
    {
        return g_p_target_w.load(std::memory_order_relaxed);
    }

    void setAuto(bool on)
    {
        g_auto.store(on, std::memory_order_relaxed);
    }

    bool autoEnabled()
    {
        return g_auto.load(std::memory_order_relaxed);
    }

    void setBoostEnabled(bool on)
    {
        g_boost_on.store(on, std::memory_order_relaxed);
    }

    bool boostEnabled()
    {
        return g_boost_on.load(std::memory_order_relaxed);
    }

    // SC8 档位预设：cap_gear / 暂停键统一切换整套参数。
    //   常规档：自动 DATA[2] + 50 W = 100 W，功率闭环 ON，超电使能 ON
    //   加速档：手动 P_target = 300 W（安全层裁剪后约 196 W），功率闭环 OFF（开环），超电使能 ON
    void applyGearPreset(bool fast)
    {
        g_fast_gear.store(fast, std::memory_order_relaxed);
        g_enable.store(true, std::memory_order_relaxed);
        if (fast)
        {
            g_auto.store(false, std::memory_order_relaxed);
            g_p_target_w.store(300.0f, std::memory_order_relaxed);
            g_boost_on.store(true, std::memory_order_relaxed);
            g_boost_w.store(50.0f, std::memory_order_relaxed);
            power_outer::setEnabled(false);
        }
        else
        {
            g_auto.store(true, std::memory_order_relaxed);
            g_boost_on.store(true, std::memory_order_relaxed);
            g_boost_w.store(50.0f, std::memory_order_relaxed);
            power_outer::setEnabled(true);
        }
    }

    bool fastGear()
    {
        return g_fast_gear.load(std::memory_order_relaxed);
    }

    void setBoostW(float watts)
    {
        if (!std::isfinite(watts)) return;
        g_boost_w.store(std::clamp(watts, 0.0f, 300.0f), std::memory_order_relaxed);
    }

    float boostW()
    {
        return g_boost_w.load(std::memory_order_relaxed);
    }

    safety::Decision powerDecision()
    {
        const auto fb = g_fb.read();
        const bool automatic = g_auto.load(std::memory_order_relaxed);
        safety::Input input{};
        input.referee_limit_w = automatic ? static_cast<float>(powerLimit())
                                           : g_p_target_w.load(std::memory_order_relaxed);
        input.referee_online = g_referee_online.load(std::memory_order_relaxed);
        input.cap_online = isOnline();
        input.cap_available = input.cap_online && fb.available != 0U;
        input.energy_pct = fb.energy_pct;
        input.energy_hold = fb.energy_hold;
        input.buffer_energy_j = g_buffer_energy_j.load(std::memory_order_relaxed);
        input.buffer_valid = input.buffer_energy_j >= 0.0f;
        // The policy applies the energy ramp exactly once.
        return safety::evaluate(input, automatic && enabled() && boostEnabled() ? boostW() : 0.0f);
    }

    float effectiveBoostW()
    {
        return powerDecision().boost_w;
    }

    float effectivePTarget()
    {
        return powerDecision().target_w;
    }

    void setRefereeLimit(const float watts)
    {
        if (std::isfinite(watts))
        {
            const auto limit = static_cast<std::uint8_t>(
                std::clamp(watts, 30.0f, 255.0f));
            // DATA[2] is the referee limit and is deliberately kept separate
            // from the local P_target boost/derating calculation.
            g_limit_w.store(limit, std::memory_order_relaxed);
        }
    }

    void setRefereeOnline(const bool online)
    {
        g_referee_online.store(online, std::memory_order_relaxed);
    }

    void setBufferEnergy(const float joules, const bool valid)
    {
        const float value = valid && std::isfinite(joules) && joules >= 0.0f ? joules : -1.0f;
        g_buffer_energy_j.store(value, std::memory_order_relaxed);
    }
}
