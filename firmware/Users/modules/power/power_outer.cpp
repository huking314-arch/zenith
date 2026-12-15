#include "power_outer.hpp"

#include <algorithm>
#include <atomic>
#include <cmath>

namespace power_outer
{
    namespace
    {
        // 超电上报功率是 1 W 分辨率、逐帧抖动约 ±12 W，必须先低通
        constexpr float kFilterHz = 0.8f;      // 一阶低通截止频率
        constexpr float kTrimLimitW = 15.0f;   // 修正量钳位
        constexpr float kIntegralLimit = 15.0f;

        std::atomic<bool>  g_enabled{true};    // 默认 ON（SC5 实测慢速外环）
        std::atomic<float> g_kp{0.02f};
        std::atomic<float> g_ki{0.004f};

        struct Inner
        {
            float filtered_w = 0.0f;
            float trim_w = 0.0f;
            float error_w = 0.0f;
            bool  valid = false;
            float invalid_for_s = 0.0f;
        };
        Inner g_inner{};
    } // namespace

    void update(const float measured_w, const float target_w, const bool measured_valid,
                const bool fault_safe, const float dt_s)
    {
        if (!g_enabled.load(std::memory_order_relaxed))
        {
            g_inner.trim_w = 0.0f;
            g_inner.valid = false;
            return;
        }

        const float dt = (std::isfinite(dt_s) && dt_s > 0.0f) ? dt_s : 0.002f;

        // 测量无效 / 故障 → 连续 0.5 s 后退出并清零
        if (!measured_valid || fault_safe || !std::isfinite(measured_w))
        {
            g_inner.invalid_for_s += dt;
            if (g_inner.invalid_for_s > 0.5f)
            {
                g_inner.trim_w = 0.0f;
                g_inner.filtered_w = 0.0f;
                g_inner.valid = false;
            }
            return;
        }
        g_inner.invalid_for_s = 0.0f;
        g_inner.valid = true;

        // 一阶低通
        const float alpha = 1.0f - std::exp(-6.2831853f * kFilterHz * dt);
        if (g_inner.filtered_w <= 0.0f)
            g_inner.filtered_w = measured_w;
        else
            g_inner.filtered_w += alpha * (measured_w - g_inner.filtered_w);

        // 误差：实测高于目标为正
        const float err = g_inner.filtered_w - target_w;
        g_inner.error_w = err;

        const float kp = g_kp.load(std::memory_order_relaxed);
        const float ki = g_ki.load(std::memory_order_relaxed);

        // 单向修正：P_target 是功率上限而不是设定值。
        // 实测低于上限是正常的（轻载），不能因此抬高上限；
        // 只有实测超过上限（err > 0）才收紧。积分下限 0 表示"只减不增"。
        g_inner.trim_w += ki * err * dt;
        g_inner.trim_w = std::clamp(g_inner.trim_w, 0.0f, kIntegralLimit);

        const float out = g_inner.trim_w + kp * std::max(0.0f, err);
        g_inner.error_w = std::clamp(out, 0.0f, kTrimLimitW);
    }

    float trimW()
    {
        // 返回含比例项与积分项的合成修正量（已钳位）
        return std::clamp(g_inner.error_w, -kTrimLimitW, kTrimLimitW);
    }

    float applyW(const float target_w)
    {
        if (!g_enabled.load(std::memory_order_relaxed) || !g_inner.valid)
            return target_w;
        return std::max(0.0f, target_w - trimW());
    }

    void setEnabled(const bool on)
    {
        g_enabled.store(on, std::memory_order_relaxed);
        if (!on)
        {
            g_inner = Inner{};
        }
    }

    bool enabled()
    {
        return g_enabled.load(std::memory_order_relaxed);
    }

    void setGains(const float kp, const float ki)
    {
        if (std::isfinite(kp) && kp >= 0.0f && kp <= 1.0f)
            g_kp.store(kp, std::memory_order_relaxed);
        if (std::isfinite(ki) && ki >= 0.0f && ki <= 1.0f)
            g_ki.store(ki, std::memory_order_relaxed);
    }

    float kp() { return g_kp.load(std::memory_order_relaxed); }
    float ki() { return g_ki.load(std::memory_order_relaxed); }

    Diag diag()
    {
        return {trimW(), g_inner.error_w, g_inner.filtered_w, g_inner.valid};
    }
} // namespace power_outer
