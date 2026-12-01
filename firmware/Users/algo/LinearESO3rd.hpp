#ifndef WILLOW_LINEARESO3RD_HPP
#define WILLOW_LINEARESO3RD_HPP
#pragma once

#include <gcem.hpp>

struct LESOConfig {
    float omega_o; // 观测器带宽 (rad/s)
    float b0;      // 控制增益名义值 (1/J, 即转动惯量的倒数)
    float ts;      // 采样周期 (s)，例如 0.001f 代表 1000Hz
};

// 使用 C++20 的类类型 NTTP 特性进行模板封装
template <LESOConfig Config>
class LinearESO {
public:
    // ==========================================
    // 编译期静态计算 (使用 gcem 和 constexpr)
    // ==========================================
    // 经典 3阶 LESO 极点配置：s^3 + 3*wo*s^2 + 3*wo^2*s + wo^3 = 0
    // 将采样时间 Ts 提前乘入增益中，彻底消除运行时的乘法常数
    static constexpr float L1 = 3.0f * Config.omega_o * Config.ts;
    static constexpr float L2 = 3.0f * gcem::pow(Config.omega_o, 2.0f) * Config.ts;
    static constexpr float L3 = gcem::pow(Config.omega_o, 3.0f) * Config.ts;
    static constexpr float B0_Ts = Config.b0 * Config.ts;
    static constexpr float Ts = Config.ts;

    // 默认构造函数
    constexpr LinearESO() noexcept = default;

    /**
     * @brief 复位/初始化观测器状态
     * @param init_pos 初始位置
     * @param init_vel 初始速度
     * @param init_dist 初始扰动
     */
    void reset(float init_pos = 0.0f, float init_vel = 0.0f, float init_dist = 0.0f) noexcept {
        m_z1 = init_pos;
        m_z2 = init_vel;
        m_z3 = init_dist;
    }

    /**
     * @brief 更新函数
     * @param y  当前关节的物理实际位置 (rad)
     * @param u  上一个周期发送给电机的真实总力矩 (Nm)
     */
    void update(float y, float u) noexcept {
        // 计算当前估计位置与真实位置的残差 (Error)
        const float e = m_z1 - y;

        // 离散化积分计算 (一阶前向欧拉法，Simultaneous Update 避免状态交叠误差)
        const float z1_next = m_z1 + Ts * m_z2 - L1 * e;
        const float z2_next = m_z2 + Ts * m_z3 - L2 * e + B0_Ts * u;
        const float z3_next = m_z3 - L3 * e;

        // 状态更新
        m_z1 = z1_next;
        m_z2 = z2_next;
        m_z3 = z3_next;
    }

    // ==========================================
    // 状态获取接口
    // ==========================================
    [[nodiscard]] float get_position() const noexcept { return m_z1; }
    [[nodiscard]] float get_velocity() const noexcept { return m_z2; }
    [[nodiscard]] float get_disturbance() const noexcept { return m_z3; }

private:
    float m_z1 = 0.0f; // 估计位置 (rad)
    float m_z2 = 0.0f; // 估计速度 (rad/s)
    float m_z3 = 0.0f; // 估计总扰动 (含未建模物理摩擦)
};
#endif //WILLOW_LINEARESO3RD_HPP
