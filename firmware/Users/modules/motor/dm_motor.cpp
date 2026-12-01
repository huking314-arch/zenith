#include "dm_motor.hpp"
#include "fdcan.h"

#include <algorithm>
#include <array>
#include <cstring>

#define ITCM_FUNC __attribute__((section(".itcm_text")))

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
    : MotorBase(can_handle, static_cast<uint32_t>(config.can_id),
                static_cast<uint32_t>(config.master_id)),
      m_config(config) {
    m_tx_header.Identifier = txStdId() & 0x7FFU;
    m_tx_header.IdType = FDCAN_STANDARD_ID;
    m_tx_header.TxFrameType = FDCAN_DATA_FRAME;
    m_tx_header.DataLength = FDCAN_DLC_BYTES_8;
    m_tx_header.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    m_tx_header.BitRateSwitch = config.classic_can ? FDCAN_BRS_OFF : FDCAN_BRS_ON;
    m_tx_header.FDFormat = config.classic_can ? FDCAN_CLASSIC_CAN : FDCAN_FD_CAN;
    m_tx_header.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    m_tx_header.MessageMarker = 0U;
}

bool DmMotor::sendFdFrame(const uint8_t *data) const {
    if (canHandle() == nullptr || data == nullptr) {
        return false;
    }
    if (HAL_FDCAN_AddMessageToTxFifoQ(
            canHandle(), &m_tx_header, const_cast<uint8_t *>(data)) != HAL_OK)
    {
        MotorBase::noteCanTxResult(canHandle(), false);
        MotorBase::logCanTxFailure(canHandle(), txStdId());
        return false;
    }
    MotorBase::noteCanTxResult(canHandle(), true);
    return true;
}

bool DmMotor::enable() {
    const bool ok = sendFdFrame(kEnableFrameData.data());
    if (ok) {
        setStatus(static_cast<uint16_t>(DmStatus::Enabled));
    }
    return ok;
}

bool DmMotor::disable() {
    const bool ok = sendFdFrame(kDisableFrameData.data());
    if (ok) {
        setStatus(static_cast<uint16_t>(DmStatus::Disabled));
    }
    return ok;
}

bool DmMotor::setZeroPoint() const
{
    return sendFdFrame(kZeroFrameData.data());
}

bool DmMotor::clearError() const
{
    return sendFdFrame(kClearErrorFrameData.data());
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

    return sendFdFrame(data);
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

bool DmMotor::upgradeBaudrate(FDCAN_HandleTypeDef *hfdcan) {
    if (hfdcan == nullptr) return false;

    HAL_FDCAN_Stop(hfdcan);
    HAL_FDCAN_DeInit(hfdcan);

    hfdcan->Init.FrameFormat = FDCAN_FRAME_CLASSIC;
    hfdcan->Init.NominalPrescaler = 1;
    hfdcan->Init.NominalSyncJumpWidth = 20;
    hfdcan->Init.NominalTimeSeg1 = 59;
    hfdcan->Init.NominalTimeSeg2 = 20;
    if (HAL_FDCAN_Init(hfdcan) != HAL_OK) return false;
    if (HAL_FDCAN_Start(hfdcan) != HAL_OK) return false;

    FDCAN_TxHeaderTypeDef tx_header{};
    tx_header.Identifier = 0x7FF;
    tx_header.IdType = FDCAN_STANDARD_ID;
    tx_header.TxFrameType = FDCAN_DATA_FRAME;
    tx_header.DataLength = FDCAN_DLC_BYTES_8;
    tx_header.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    tx_header.BitRateSwitch = FDCAN_BRS_ON;
    tx_header.FDFormat = FDCAN_FD_CAN;
    tx_header.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    tx_header.MessageMarker = 0;

    for (uint8_t id = 1; id <= 7; ++id) {
        uint8_t cmd[8]{};
        cmd[0] = id;
        cmd[1] = 0x00;
        cmd[2] = 0x55;
        cmd[3] = 0x23;
        cmd[4] = 0x09;
        HAL_FDCAN_AddMessageToTxFifoQ(hfdcan, &tx_header, cmd);
        HAL_Delay(2);

        uint8_t save[8]{};
        save[0] = id;
        save[1] = 0x00;
        save[2] = 0xAA;
        HAL_FDCAN_AddMessageToTxFifoQ(hfdcan, &tx_header, save);
        HAL_Delay(2);
    }

    HAL_Delay(60);

    HAL_FDCAN_Stop(hfdcan);
    HAL_FDCAN_DeInit(hfdcan);

    hfdcan->Init.FrameFormat = FDCAN_FRAME_FD_BRS;
    hfdcan->Init.NominalPrescaler = 5;
    hfdcan->Init.NominalSyncJumpWidth = 4;
    hfdcan->Init.NominalTimeSeg1 = 14;
    hfdcan->Init.NominalTimeSeg2 = 5;
    hfdcan->Init.DataPrescaler = 1;
    hfdcan->Init.DataSyncJumpWidth = 4;
    hfdcan->Init.DataTimeSeg1 = 15;
    hfdcan->Init.DataTimeSeg2 = 4;

    return HAL_FDCAN_Init(hfdcan) == HAL_OK;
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
