#include "dm_motor.hpp"
#include "can_detail.hpp"

#include <algorithm>
#include <array>
#include <cstring>

namespace {
constexpr std::array<uint8_t, 8> kEnableFrameData = {0xFF, 0xFF, 0xFF, 0xFF,
                                                      0xFF, 0xFF, 0xFF, 0xFC};
constexpr std::array<uint8_t, 8> kDisableFrameData = {0xFF, 0xFF, 0xFF, 0xFF,
                                                        0xFF, 0xFF, 0xFF, 0xFD};
constexpr std::array<uint8_t, 8> kZeroFrameData = {0xFF, 0xFF, 0xFF, 0xFF,
                                                     0xFF, 0xFF, 0xFF, 0xFE};
constexpr std::array<uint8_t, 8> kClearErrorFrameData = {0xFF, 0xFF, 0xFF, 0xFF,
                                                          0xFF, 0xFF, 0xFF, 0xFB};

constexpr int32_t POS_BITS = 16;
constexpr int32_t VEL_BITS = 12;
constexpr int32_t T_BITS = 12;
constexpr int32_t KP_BITS = 12;
constexpr int32_t KD_BITS = 12;

void put_float_le(uint8_t* dst, const float value)
{
    std::memcpy(dst, &value, sizeof(float));
}

void put_u16_le(uint8_t* dst, const uint16_t value)
{
    dst[0] = static_cast<uint8_t>(value & 0xFFU);
    dst[1] = static_cast<uint8_t>((value >> 8) & 0xFFU);
}

} // namespace

namespace motor {
DmMotor::DmMotor(FDCAN_HandleTypeDef *can_handle, const DmMotorConfig &config)
    : MotorBase(can_handle, config.can_id, config.master_id) {}

bool DmMotor::enable() {
    const bool ok = sendStdFrame(txStdId(), kEnableFrameData.data(), kEnableFrameData.size());
    if (ok) {
        setStatus(static_cast<uint16_t>(DmStatus::Enabled));
    }
    return ok;
}

bool DmMotor::disable() {
    const bool ok = sendStdFrame(txStdId(), kDisableFrameData.data(), kDisableFrameData.size());
    if (ok) {
        setStatus(static_cast<uint16_t>(DmStatus::Disabled));
    }
    return ok;
}

bool DmMotor::setZeroPoint() const
{
    return sendStdFrame(txStdId(), kZeroFrameData.data(), kZeroFrameData.size());
}

bool DmMotor::clearError() const
{
    return sendStdFrame(txStdId(), kClearErrorFrameData.data(), kClearErrorFrameData.size());
}

ITCM_FUNC bool DmMotor::sendMitFrame(const float p_des, const float v_des,
                            const float kp, const float kd, const float t_ff) const
{
    uint8_t data[8]{};

    const auto p_val =
        static_cast<uint16_t>(float_to_uint(p_des, POS_BITS, m_p_min, m_p_max));
    const auto v_val =
        static_cast<uint16_t>(float_to_uint(v_des, VEL_BITS, m_v_min, m_v_max));
    const auto kp_val =
        static_cast<uint16_t>(float_to_uint(kp, KP_BITS, m_kp_min, m_kp_max));
    const auto kd_val =
        static_cast<uint16_t>(float_to_uint(kd, KD_BITS, m_kd_min, m_kd_max));
    const auto t_val =
        static_cast<uint16_t>(float_to_uint(t_ff, T_BITS, m_t_min, m_t_max));

    data[0] = static_cast<uint8_t>(p_val >> 8);
    data[1] = static_cast<uint8_t>(p_val & 0xFF);
    data[2] = static_cast<uint8_t>(v_val >> 4);
    data[3] = static_cast<uint8_t>(((v_val & 0x0F) << 4) | (kp_val >> 8));
    data[4] = static_cast<uint8_t>(kp_val & 0xFF);
    data[5] = static_cast<uint8_t>(kd_val >> 4);
    data[6] = static_cast<uint8_t>(((kd_val & 0x0F) << 4) | (t_val >> 8));
    data[7] = static_cast<uint8_t>(t_val & 0xFF);

    return sendStdFrame(txStdId(), data, sizeof(data));
}

ITCM_FUNC bool DmMotor::sendPosVelFrame(const float p_des, const float v_des) const
{
    uint8_t data[8]{};
    put_float_le(&data[0], p_des);
    put_float_le(&data[4], v_des);
    return sendStdFrame((txStdId() + 0x100U) & 0x7FFU, data, 8);
}

ITCM_FUNC bool DmMotor::sendVelocityFrame(const float v_des) const
{
    uint8_t data[4]{};
    put_float_le(&data[0], v_des);
    return sendStdFrame((txStdId() + 0x200U) & 0x7FFU, data, 4);
}

ITCM_FUNC bool DmMotor::sendHybridFrame(const float p_des,
                                        const float v_limit,
                                        const float current_limit_norm) const
{
    uint8_t data[8]{};
    const float v_clamped = std::clamp(v_limit, 0.0f, 100.0f);
    const float i_clamped = std::clamp(current_limit_norm, 0.0f, 1.0f);
    const auto v_raw = static_cast<uint16_t>(std::clamp(
        static_cast<int>(v_clamped * 100.0f), 0, 10000));
    const auto i_raw = static_cast<uint16_t>(std::clamp(
        static_cast<int>(i_clamped * 10000.0f), 0, 10000));

    put_float_le(&data[0], p_des);
    put_u16_le(&data[4], v_raw);
    put_u16_le(&data[6], i_raw);
    return sendStdFrame((txStdId() + 0x300U) & 0x7FFU, data, 8);
}

bool DmMotor::switchControlMode(const DmMode mode) const
{
    const uint16_t can = txStdId() & 0xFFFFU;
    uint8_t data[8]{};
    data[0] = static_cast<uint8_t>(can & 0xFF);
    data[1] = static_cast<uint8_t>((can >> 8) & 0xFF);
    data[2] = 0x55;
    data[3] = 0x0A;
    data[4] = static_cast<uint8_t>(mode);

    return sendStdFrame(0x7FFU, data, 8);
}

bool DmMotor::setSpeedRadPerSec(const float speed_rad_s) {
    m_target_speed_rad_s = speed_rad_s;
    return sendMitFrame(0.0F, m_target_speed_rad_s, 0.0F, 0.0F, 0.0F);
}

ITCM_FUNC void DmMotor::onCanRx(const uint8_t* data, uint32_t len) {
    if (data == nullptr || len < 8U) return;

    const auto pos_raw = static_cast<uint16_t>((data[1] << 8) | data[2]);
    const auto vel_raw = static_cast<uint16_t>((data[3] << 4) | (data[4] >> 4));
    const auto tor_raw = static_cast<uint16_t>(((data[4] & 0x0FU) << 8) | data[5]);
    const auto st = static_cast<uint8_t>((data[0] >> 4) & 0x0FU);

    const float pos =
        uint_to_float(pos_raw, POS_BITS, m_p_min, m_p_max);
    const float vel =
        uint_to_float(vel_raw, VEL_BITS, m_v_min, m_v_max);
    const float tor =
        uint_to_float(tor_raw, T_BITS, m_t_min, m_t_max);

    updateFeedback(vel, 0.0F, tor, pos, pos_raw, vel_raw, tor_raw, st);
    setStatus(st);
}

const char* DmMotor::statusStr() const {
    switch (static_cast<DmStatus>(status())) {
    case DmStatus::Disabled:     return "Disabled";
    case DmStatus::Enabled:      return "Enabled";
    case DmStatus::OverVoltage:  return "Over Voltage";
    case DmStatus::UnderVoltage: return "Under Voltage";
    case DmStatus::OverCurrent:  return "Over Current";
    case DmStatus::MosOverTemp:  return "MOS Over Temp";
    case DmStatus::CoilOverTemp: return "Coil Over Temp";
    case DmStatus::CommLost:     return "Comm Lost";
    case DmStatus::Overload:     return "Overload";
    default:                     return "Unknown";
    }
}

void DmMotor::setModel(const float p_min, const float p_max,
                        const float v_min, const float v_max,
                        const float t_min, const float t_max,
                        const float kp_min, const float kp_max,
                        const float kd_min, const float kd_max)
{
    m_p_min = p_min; m_p_max = p_max;
    m_v_min = v_min; m_v_max = v_max;
    m_t_min = t_min; m_t_max = t_max;
    m_kp_min = kp_min; m_kp_max = kp_max;
    m_kd_min = kd_min; m_kd_max = kd_max;
}

} // namespace motor
