#ifndef WILLOW_FRICTIONCOMPENSATOR_HPP
#define WILLOW_FRICTIONCOMPENSATOR_HPP

#include "gcem.hpp"

struct FrictionConfig
{
    float tc0 = 0.0168f; // 基础库伦摩擦 (Nm)
    float f_L = 0.0f; // 负载摩擦系数 (无量纲)
    float B = 0.000037f; // 粘性摩擦系数 (Nm*s/rad)
    float alpha = 5.0f; // Tanh 缩放因子
};

class FrictionCompensator
{
public:
    explicit constexpr FrictionCompensator(const FrictionConfig& config) noexcept
        : m_config(config)
    {
    }

    /**
     * @brief 实时计算摩擦力补偿力矩
     * @param v      实际/期望转速 (rad/s)
     * @param tau_L  实际负载扭矩 (Nm)
     * @return 摩擦力补偿力矩 (Nm)
     *
     * @note 故意不内联 + 非 constexpr，确保调试器(Ozone)中修改 m_config
     *       能实时生效。内联 + constexpr 会让编译器把 tc0 硬编码为立即数。
     */
    [[nodiscard, gnu::noinline]] float calculate(float v, float tau_L) const noexcept
    {
        const float abs_tau_L = gcem::abs(tau_L);
        const float tanh_val = gcem::tanh(m_config.alpha * v);
        return (m_config.tc0 + m_config.f_L * abs_tau_L) * tanh_val + (m_config.B * v);
    }

    void setConfig(const FrictionConfig& config) noexcept
    {
        m_config = config;
    }

    // 获取当前配置的只读引用
    [[nodiscard]] constexpr const FrictionConfig& getConfig() const noexcept
    {
        return m_config;
    }

private:
    FrictionConfig m_config;
};


#endif //WILLOW_FRICTIONCOMPENSATOR_HPP
