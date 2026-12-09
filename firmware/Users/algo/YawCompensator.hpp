#pragma once

#include <cmath>


// 角度约定：与底盘右手系一致，绕 +Z 逆时针为正，单位 rad。
namespace algo
{
    struct YawGains
    {
        // 角度 P：rad 偏差 -> rad/s 补偿
        float kp{2.0f};
        // 角速度 D：rad/s 陀螺反馈 -> rad/s 补偿
        float kd{0.05f};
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

        // 清空旧状态
        void reset()
        {
            m_target_rad = 0.0f;
            m_has_target = false;
            m_last_comp = 0.0f;
        }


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

            if (std::fabs(vw_cmd_rad_s) > m_gains.cmd_deadband_rad_s)
            {
                m_target_rad = yaw;
                m_has_target = true;
                m_last_comp = 0.0f;
                return vw_cmd_rad_s;
            }

            // 首次进入保持
            if (!m_has_target)
            {
                m_target_rad = yaw;
                m_has_target = true;
            }

            // 最小角差
            const float error = wrapToPi(m_target_rad - yaw);

            float comp = m_gains.kp * error;
            if (std::isfinite(gyro_z_rad_s))
                comp -= m_gains.kd * gyro_z_rad_s;

            if (comp > m_gains.max_comp_rad_s)
                comp = m_gains.max_comp_rad_s;
            else if (comp < -m_gains.max_comp_rad_s)
                comp = -m_gains.max_comp_rad_s;

            // 输出死区补偿量小于这个值时直接当 0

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
