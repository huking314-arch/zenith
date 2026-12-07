#pragma once

#include <cmath>

// Yaw 航向保持与纠偏。
//
// 纯算法：不依赖 HAL / FreeRTOS / CAN / 全局状态，给定相同输入必然得到相同
// 输出，可以像 MecanumSolver 一样做确定性校验。
//
// 用途：麦轮平移时四个轮子的辊子受力不完全对称，车体很容易慢慢偏航。直行、
// 横移、静止这些"不希望自转"的工况下，用 IMU 的 yaw 锁定一个目标航向，把
// 偏差转成补偿角速度叠加到 solver 的 vw 上。
//
// 角度约定：与底盘右手系一致，绕 +Z 逆时针为正，单位 rad。
namespace algo
{
    struct YawGains
    {
        // 角度 P：rad 偏差 -> rad/s 补偿
        float kp{2.0f};
        // 角速度 D：rad/s 陀螺反馈 -> rad/s 补偿（抑制超调与振荡）
        float kd{0.05f};
        // 补偿量安全限幅，rad/s。再大就会出现"抢方向"的感觉。
        float max_comp_rad_s{1.5f};
        // 主动自转判定死区，rad/s。|vw_cmd| 超过它就认为在有意转向，
        // 此时不纠偏，只跟随更新目标航向。
        float cmd_deadband_rad_s{0.15f};
    };

    // 把角度展开到 (-pi, pi]。
    inline float wrapToPi(float angle)
    {
        constexpr float kTwoPi = 6.283185307179586f;
        constexpr float kPi = 3.141592653589793f;
        // 用 fmod 而不是循环减法：输入可能是几千弧度以外的大数（长时间积分）。
        angle = std::fmod(angle + kPi, kTwoPi);
        if (angle < 0.0f)
            angle += kTwoPi;
        return angle - kPi;
    }

    class YawCompensator
    {
    public:
        YawCompensator() = default;

        void setGains(const YawGains& gains) { m_gains = gains; }
        [[nodiscard]] const YawGains& gains() const { return m_gains; }

        // 清空保持状态，下一次 update() 会重新锁定当前航向。
        void reset()
        {
            m_target_rad = 0.0f;
            m_has_target = false;
            m_last_comp = 0.0f;
        }

        // 输入：期望车体速度（只用 vw），当前 yaw，陀螺 z，周期。
        // 返回：叠加补偿后的 vw（rad/s）。调用方把它塞回 twist 再进 solver。
        float update(const float vw_cmd_rad_s, const float yaw_rad,
                     const float gyro_z_rad_s, const float dt_s)
        {
            (void)dt_s;

            if (!std::isfinite(vw_cmd_rad_s) || !std::isfinite(yaw_rad))
            {
                m_last_comp = 0.0f;
                return vw_cmd_rad_s;
            }

            const float yaw = wrapToPi(yaw_rad);

            // 有意自转：不纠偏，目标航向跟随当前值，避免退出旋转时突然纠正。
            if (std::fabs(vw_cmd_rad_s) > m_gains.cmd_deadband_rad_s)
            {
                m_target_rad = yaw;
                m_has_target = true;
                m_last_comp = 0.0f;
                return vw_cmd_rad_s;
            }

            // 首次进入保持：锁定当前航向。
            if (!m_has_target)
            {
                m_target_rad = yaw;
                m_has_target = true;
            }

            // 最小角差：直接相减会在 ±pi 处跳变，wrap 之后才是真实的偏差。
            const float error = wrapToPi(m_target_rad - yaw);

            float comp = m_gains.kp * error;
            if (std::isfinite(gyro_z_rad_s))
                comp -= m_gains.kd * gyro_z_rad_s;

            if (comp > m_gains.max_comp_rad_s)
                comp = m_gains.max_comp_rad_s;
            else if (comp < -m_gains.max_comp_rad_s)
                comp = -m_gains.max_comp_rad_s;

            // 输出死区：补偿量小于这个值时直接当 0

            constexpr float kMinCompRadS = 0.01f;
            if (comp < kMinCompRadS && comp > -kMinCompRadS)
            comp = 0.0f;

            m_last_comp = comp;
            return vw_cmd_rad_s + comp;
        }

        [[nodiscard]] bool holding() const { return m_has_target; }
        [[nodiscard]] float targetRad() const { return m_target_rad; }
        [[nodiscard]] float lastCompRadS() const { return m_last_comp; }

    private:
        YawGains m_gains{};
        float m_target_rad{0.0f};
        float m_last_comp{0.0f};
        bool m_has_target{false};
    };
}
