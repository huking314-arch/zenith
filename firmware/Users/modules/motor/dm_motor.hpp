#ifndef INC_4PI_DM_MOTOR_HPP
#define INC_4PI_DM_MOTOR_HPP

#include "motor_base.hpp"

namespace motor
{
    enum class DmStatus : uint16_t
    {
        Disabled = 0,
        Enabled = 1,
        OverVoltage = 8,
        UnderVoltage = 9,
        OverCurrent = 0xA,
        MosOverTemp = 0xB,
        CoilOverTemp = 0xC,
        CommLost = 0xD,
        Overload = 0xE,
    };

    enum class DmMode : uint8_t
    {
        MIT = 1,
        POSVEL = 2,
        VEL = 3,
        HYBRID = 4,
    };

    struct J4310Model
    {
        static constexpr float V_MIN = -30.0f;
        static constexpr float V_MAX = 30.0f;
        static constexpr float P_MIN = -12.5f;
        static constexpr float P_MAX = 12.5f;
        static constexpr float T_MIN = -10.0f;
        static constexpr float T_MAX = 10.0f;
        static constexpr float KP_MIN = 0.0f;
        static constexpr float KP_MAX = 500.0f;
        static constexpr float KD_MIN = 0.0f;
        static constexpr float KD_MAX = 5.0f;
    };

    struct J4340Model
    {
        static constexpr float V_MIN = -10.0f;
        static constexpr float V_MAX = 10.0f;
        static constexpr float P_MIN = -12.5f;
        static constexpr float P_MAX = 12.5f;
        static constexpr float T_MIN = -28.0f;
        static constexpr float T_MAX = 28.0f;
        static constexpr float KP_MIN = 0.0f;
        static constexpr float KP_MAX = 500.0f;
        static constexpr float KD_MIN = 0.0f;
        static constexpr float KD_MAX = 5.0f;
    };

    struct J6220Model
    {
        static constexpr float V_MIN = -45.0f;
        static constexpr float V_MAX = 45.0f;
        static constexpr float P_MIN = -12.5f;
        static constexpr float P_MAX = 12.5f;
        static constexpr float T_MIN = -10.0f;
        static constexpr float T_MAX = 10.0f;
        static constexpr float KP_MIN = 0.0f;
        static constexpr float KP_MAX = 500.0f;
        static constexpr float KD_MIN = 0.0f;
        static constexpr float KD_MAX = 5.0f;
    };

    struct J8006Model
    {
        static constexpr float V_MIN = -45.0f;
        static constexpr float V_MAX = 45.0f;
        static constexpr float P_MIN = -12.5f;
        static constexpr float P_MAX = 12.5f;
        static constexpr float T_MIN = -20.0f;
        static constexpr float T_MAX = 20.0f;
        static constexpr float KP_MIN = 0.0f;
        static constexpr float KP_MAX = 500.0f;
        static constexpr float KD_MIN = 0.0f;
        static constexpr float KD_MAX = 5.0f;
    };

    struct J3507Model
    {
        static constexpr float V_MIN = -50.0f;
        static constexpr float V_MAX = 50.0f;
        static constexpr float P_MIN = -12.566f;
        static constexpr float P_MAX = 12.566f;
        static constexpr float T_MIN = -5.0f;
        static constexpr float T_MAX = 5.0f;
        static constexpr float KP_MIN = 0.0f;
        static constexpr float KP_MAX = 500.0f;
        static constexpr float KD_MIN = 0.0f;
        static constexpr float KD_MAX = 5.0f;
    };

    struct J3510HModel
    {
        static constexpr float V_MIN = -280.0f;
        static constexpr float V_MAX = 280.0f;
        static constexpr float P_MIN = -12.5f;
        static constexpr float P_MAX = 12.5f;
        static constexpr float T_MIN = -1.0f;
        static constexpr float T_MAX = 1.0f;
        static constexpr float KP_MIN = 0.0f;
        static constexpr float KP_MAX = 500.0f;
        static constexpr float KD_MIN = 0.0f;
        static constexpr float KD_MAX = 5.0f;
    };

    struct DmMotorConfig
    {
        uint16_t can_id{};
        uint16_t master_id{};
        bool classic_can{false};
    };

    class DmMotor final : public MotorBase
    {
    public:
        explicit DmMotor(FDCAN_HandleTypeDef* can_handle,
                         const DmMotorConfig& config);

        bool enable() override;
        bool disable() override;
        bool setSpeedRadPerSec(float speed_rad_s) override;
        void onCanRx(const uint8_t* data, uint32_t len) override;

        static bool upgradeBaudrate(FDCAN_HandleTypeDef* hfdcan);

        bool sendMitFrame(float p_des, float v_des, float kp, float kd, float t_ff) const;
        bool sendPosVelFrame(float p_des, float v_des) const;
        bool sendVelocityFrame(float v_des) const;
        bool sendHybridFrame(float p_des, float v_limit, float current_limit_norm) const;

        bool switchControlMode(DmMode mode) const;

        void setModel(float p_min, float p_max,
                      float v_min, float v_max,
                      float t_min, float t_max,
                      float kp_min, float kp_max,
                      float kd_min, float kd_max);

        bool setZeroPoint() const;
        bool clearError() const;

    private:
        bool sendFdFrame(const uint8_t* data) const;

        static constexpr float uint_to_float(int x_int, int bits, float x_min, float x_max);
        static constexpr int float_to_uint(float x, int bits, float x_min, float x_max);

        DmMotorConfig m_config;
        float m_target_speed_rad_s{};

        float m_p_min{J4310Model::P_MIN};
        float m_p_max{J4310Model::P_MAX};
        float m_v_min{J4310Model::V_MIN};
        float m_v_max{J4310Model::V_MAX};
        float m_t_min{J4310Model::T_MIN};
        float m_t_max{J4310Model::T_MAX};
        float m_kp_min{J4310Model::KP_MIN};
        float m_kp_max{J4310Model::KP_MAX};
        float m_kd_min{J4310Model::KD_MIN};
        float m_kd_max{J4310Model::KD_MAX};

        mutable FDCAN_TxHeaderTypeDef m_tx_header{};
    };

    constexpr float DmMotor::uint_to_float(const int x_int, const int bits,
                                           const float x_min, const float x_max)
    {
        const float span = x_max - x_min;
        return static_cast<float>(x_int) * span /
            static_cast<float>((1 << bits) - 1) + x_min;
    }

    constexpr int DmMotor::float_to_uint(const float x, const int bits,
                                         const float x_min, const float x_max)
    {
        if (x <= x_min) return 0;
        if (x >= x_max) return (1 << bits) - 1;
        const float span = x_max - x_min;
        return static_cast<int>((x - x_min) *
            static_cast<float>((1 << bits) - 1) / span);
    }
}

#endif
