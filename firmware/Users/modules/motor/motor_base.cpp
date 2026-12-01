#include "motor_base.hpp"
#include "../logging/logging.h"

#include <algorithm>
#include <limits>

#define ITCM_FUNC __attribute__((section(".itcm_text")))

#ifndef FLORID_ENABLE_H7_STATE_DIAG
#define FLORID_ENABLE_H7_STATE_DIAG 0
#endif

namespace {
uint32_t len_to_dlc(const uint32_t len) {
    switch (len) {
    case 0:
        return FDCAN_DLC_BYTES_0;
    case 1:
        return FDCAN_DLC_BYTES_1;
    case 2:
        return FDCAN_DLC_BYTES_2;
    case 3:
        return FDCAN_DLC_BYTES_3;
    case 4:
        return FDCAN_DLC_BYTES_4;
    case 5:
        return FDCAN_DLC_BYTES_5;
    case 6:
        return FDCAN_DLC_BYTES_6;
    case 7:
        return FDCAN_DLC_BYTES_7;
    default:
        return FDCAN_DLC_BYTES_8;
    }
}

void log_can_tx_failure(FDCAN_HandleTypeDef *handle, const uint32_t std_id) {
    if (handle == nullptr) {
        log_err("can tx fail: null handle id=0x%03lx", std_id & 0x7FFUL);
        return;
    }

    static uint32_t last_log_ms = 0U;
    const uint32_t now = HAL_GetTick();
    if ((now - last_log_ms) < 100U) {
        return;
    }
    last_log_ms = now;

    FDCAN_ProtocolStatusTypeDef ps{};
    FDCAN_ErrorCountersTypeDef ec{};
    const HAL_StatusTypeDef ps_st = HAL_FDCAN_GetProtocolStatus(handle, &ps);
    const HAL_StatusTypeDef ec_st = HAL_FDCAN_GetErrorCounters(handle, &ec);
    const uint32_t tx_free = HAL_FDCAN_GetTxFifoFreeLevel(handle);
    const uint32_t err = HAL_FDCAN_GetError(handle);

    if (ps_st != HAL_OK || ec_st != HAL_OK) {
        log_err("can tx fail id=0x%03lx err=0x%08lx tx_free=%lu st=%d ps=%d ec=%d",
                std_id & 0x7FFUL, err, tx_free, static_cast<int>(HAL_FDCAN_GetState(handle)),
                static_cast<int>(ps_st), static_cast<int>(ec_st));
        return;
    }

    log_err("can tx fail id=0x%03lx err=0x%08lx tx_free=%lu st=%d lec=%lu dlec=%lu act=%lu ep=%lu wrn=%lu bo=%lu tec=%lu rec=%lu",
            std_id & 0x7FFUL, err, tx_free, static_cast<int>(HAL_FDCAN_GetState(handle)),
            ps.LastErrorCode, ps.DataLastErrorCode, ps.Activity, ps.ErrorPassive, ps.Warning,
            ps.BusOff, ec.TxErrorCnt, ec.RxErrorCnt);
}

} // namespace

namespace motor {

#if FLORID_ENABLE_H7_STATE_DIAG
namespace {
struct CanBusDiagCounters {
    uint32_t tx_ok = 0;
    uint32_t tx_fail = 0;
    uint32_t tx_free_min = std::numeric_limits<uint32_t>::max();
    uint32_t rx_irq = 0;
    uint32_t rx_msg = 0;
    uint32_t rx_nonstd = 0;
    uint32_t rx_unknown = 0;
    uint32_t rx_fifo0_fill_max = 0;
    uint32_t rx_fifo0_full_evt = 0;
    uint32_t rx_fifo0_lost_evt = 0;
};

CanBusDiagCounters g_can_diag{};
}
#endif

MotorBase::MotorBase(FDCAN_HandleTypeDef *can_handle, const uint32_t tx_std_id,
                     const uint32_t rx_std_id)
    : m_can_handle(can_handle), m_tx_std_id(tx_std_id), m_rx_std_id(rx_std_id) {
    if (m_rx_std_id < s_registry.size()) {
        s_registry[m_rx_std_id] = this;
    }
}

MotorBase::~MotorBase() {
    if (m_rx_std_id < s_registry.size()) {
        s_registry[m_rx_std_id] = nullptr;
    }
}

bool MotorBase::init() {
    return initBus(m_can_handle);
}

bool MotorBase::initBus(FDCAN_HandleTypeDef *hfdcan) {
    if (hfdcan == nullptr) {
        return false;
    }
    if (s_bus_inited && s_can_handle == hfdcan) {
        return true;
    }

    uint32_t min_id = 0x7FFU;
    uint32_t max_id = 0x000U;
    bool has_any = false;
    for (size_t i = 0; i < s_registry.size(); ++i) {
        if (s_registry[i] != nullptr) {
            if (!has_any || i < min_id) min_id = static_cast<uint32_t>(i);
            if (!has_any || i > max_id) max_id = static_cast<uint32_t>(i);
            has_any = true;
        }
    }
    if (!has_any) {
        return false;
    }

    FDCAN_FilterTypeDef filter{};
    filter.IdType = FDCAN_STANDARD_ID;
    filter.FilterIndex = 0;
    filter.FilterType = FDCAN_FILTER_RANGE;
    filter.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
    filter.FilterID1 = min_id;
    filter.FilterID2 = max_id;
    if (HAL_FDCAN_ConfigFilter(hfdcan, &filter) != HAL_OK) {
        return false;
    }

    if (HAL_FDCAN_ConfigGlobalFilter(hfdcan, FDCAN_ACCEPT_IN_RX_FIFO0,
                                     FDCAN_ACCEPT_IN_RX_FIFO0,
                                     FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE) !=
        HAL_OK) {
        return false;
    }

    if (HAL_FDCAN_Start(hfdcan) != HAL_OK &&
        HAL_FDCAN_GetState(hfdcan) != HAL_FDCAN_STATE_BUSY) {
        return false;
    }

    if (HAL_FDCAN_ActivateNotification(hfdcan,
                                       FDCAN_IT_RX_FIFO0_NEW_MESSAGE
                                       | FDCAN_IT_RX_FIFO0_FULL
                                       | FDCAN_IT_RX_FIFO0_MESSAGE_LOST,
                                       0) != HAL_OK) {
        return false;
    }

    s_can_handle = hfdcan;
    s_bus_inited = true;
    return true;
}

bool MotorBase::initCanBus(FDCAN_HandleTypeDef *hfdcan) {
    if (hfdcan == nullptr) {
        return false;
    }

    // Stop and deinit to fully reset the peripheral.
    // HAL_FDCAN_Stop may fail (not BUSY yet), but DeInit ignores the return.
    HAL_FDCAN_Stop(hfdcan);
    HAL_FDCAN_DeInit(hfdcan);

    hfdcan->Init.FrameFormat = FDCAN_FRAME_CLASSIC;
    hfdcan->Init.NominalPrescaler = 5;
    hfdcan->Init.NominalSyncJumpWidth = 1;
    hfdcan->Init.NominalTimeSeg1 = 15;
    hfdcan->Init.NominalTimeSeg2 = 4;

    if (HAL_FDCAN_Init(hfdcan) != HAL_OK) {
        return false;
    }

    uint32_t min_id = 0x7FFU;
    uint32_t max_id = 0x000U;
    bool has_any = false;
    for (size_t i = 0; i < s_registry.size(); ++i) {
        if (s_registry[i] != nullptr) {
            if (!has_any || i < min_id) min_id = static_cast<uint32_t>(i);
            if (!has_any || i > max_id) max_id = static_cast<uint32_t>(i);
            has_any = true;
        }
    }
    if (!has_any) {
        return false;
    }

    FDCAN_FilterTypeDef filter{};
    filter.IdType = FDCAN_STANDARD_ID;
    filter.FilterIndex = 0;
    filter.FilterType = FDCAN_FILTER_RANGE;
    filter.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
    filter.FilterID1 = min_id;
    filter.FilterID2 = max_id;
    if (HAL_FDCAN_ConfigFilter(hfdcan, &filter) != HAL_OK) {
        return false;
    }

    if (HAL_FDCAN_ConfigGlobalFilter(hfdcan, FDCAN_ACCEPT_IN_RX_FIFO0,
                                     FDCAN_ACCEPT_IN_RX_FIFO0,
                                     FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE) !=
        HAL_OK) {
        return false;
    }

    if (HAL_FDCAN_Start(hfdcan) != HAL_OK &&
        HAL_FDCAN_GetState(hfdcan) != HAL_FDCAN_STATE_BUSY) {
        return false;
    }

    if (HAL_FDCAN_ActivateNotification(hfdcan,
                                       FDCAN_IT_RX_FIFO0_NEW_MESSAGE
                                       | FDCAN_IT_RX_FIFO0_FULL
                                       | FDCAN_IT_RX_FIFO0_MESSAGE_LOST,
                                       0) != HAL_OK) {
        return false;
    }

    s_can_handle = hfdcan;
    s_bus_inited = true;
    return true;
}

void MotorBase::logCanTxFailure(FDCAN_HandleTypeDef *handle, const uint32_t std_id)
{
    log_can_tx_failure(handle, std_id);
}

ITCM_FUNC void MotorBase::noteCanTxResult(FDCAN_HandleTypeDef *handle, const bool ok)
{
#if FLORID_ENABLE_H7_STATE_DIAG
    if (ok)
        ++g_can_diag.tx_ok;
    else
        ++g_can_diag.tx_fail;

    if (handle != nullptr)
    {
        const uint32_t tx_free = HAL_FDCAN_GetTxFifoFreeLevel(handle);
        if (tx_free < g_can_diag.tx_free_min)
            g_can_diag.tx_free_min = tx_free;
    }
#else
    (void)handle;
    (void)ok;
#endif
}

CanBusDiag MotorBase::snapshotCanBusDiag(const bool reset)
{
    CanBusDiag out{};
#if FLORID_ENABLE_H7_STATE_DIAG
    out.tx_ok = g_can_diag.tx_ok;
    out.tx_fail = g_can_diag.tx_fail;
    out.tx_free_min = g_can_diag.tx_free_min == std::numeric_limits<uint32_t>::max()
        ? 0U
        : g_can_diag.tx_free_min;
    out.rx_irq = g_can_diag.rx_irq;
    out.rx_msg = g_can_diag.rx_msg;
    out.rx_nonstd = g_can_diag.rx_nonstd;
    out.rx_unknown = g_can_diag.rx_unknown;
    out.rx_fifo0_fill_max = g_can_diag.rx_fifo0_fill_max;
    out.rx_fifo0_full_evt = g_can_diag.rx_fifo0_full_evt;
    out.rx_fifo0_lost_evt = g_can_diag.rx_fifo0_lost_evt;

    if (s_can_handle != nullptr)
    {
        out.tx_free_now = HAL_FDCAN_GetTxFifoFreeLevel(s_can_handle);
        out.rx_fifo0_fill_now = HAL_FDCAN_GetRxFifoFillLevel(s_can_handle, FDCAN_RX_FIFO0);
        out.hal_error = HAL_FDCAN_GetError(s_can_handle);
        out.hal_state = static_cast<uint32_t>(HAL_FDCAN_GetState(s_can_handle));

        FDCAN_ProtocolStatusTypeDef ps{};
        if (HAL_FDCAN_GetProtocolStatus(s_can_handle, &ps) == HAL_OK)
        {
            out.lec = ps.LastErrorCode;
            out.dlec = ps.DataLastErrorCode;
            out.activity = ps.Activity;
            out.error_passive = ps.ErrorPassive;
            out.warning = ps.Warning;
            out.bus_off = ps.BusOff;
        }

        FDCAN_ErrorCountersTypeDef ec{};
        if (HAL_FDCAN_GetErrorCounters(s_can_handle, &ec) == HAL_OK)
        {
            out.tx_error_cnt = ec.TxErrorCnt;
            out.rx_error_cnt = ec.RxErrorCnt;
        }
    }

    if (reset)
    {
        g_can_diag = {};
        g_can_diag.tx_free_min = std::numeric_limits<uint32_t>::max();
    }
#else
    (void)reset;
#endif

    return out;
}

ITCM_FUNC void MotorBase::dispatchFromIsr(FDCAN_HandleTypeDef *hfdcan, const uint32_t rx_fifo0_its) {
#if FLORID_ENABLE_H7_STATE_DIAG
    ++g_can_diag.rx_irq;
    if ((rx_fifo0_its & FDCAN_IT_RX_FIFO0_FULL) != 0U)
        ++g_can_diag.rx_fifo0_full_evt;
    if ((rx_fifo0_its & FDCAN_IT_RX_FIFO0_MESSAGE_LOST) != 0U)
        ++g_can_diag.rx_fifo0_lost_evt;

    const uint32_t fill = HAL_FDCAN_GetRxFifoFillLevel(hfdcan, FDCAN_RX_FIFO0);
    if (fill > g_can_diag.rx_fifo0_fill_max)
        g_can_diag.rx_fifo0_fill_max = fill;
#else
    (void)rx_fifo0_its;
#endif

    FDCAN_RxHeaderTypeDef rx_header{};
    uint8_t data[8]{};
    while (HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0, &rx_header, data) == HAL_OK) {
#if FLORID_ENABLE_H7_STATE_DIAG
        ++g_can_diag.rx_msg;
#endif
        if (rx_header.IdType != FDCAN_STANDARD_ID) {
#if FLORID_ENABLE_H7_STATE_DIAG
            ++g_can_diag.rx_nonstd;
#endif
            continue;
        }
        const uint32_t id = rx_header.Identifier & 0x7FFU;
        if (id < s_registry.size() && s_registry[id] != nullptr) {
            s_registry[id]->onCanRx(data, dlcToLength(rx_header.DataLength));
        } else {
#if FLORID_ENABLE_H7_STATE_DIAG
            ++g_can_diag.rx_unknown;
#endif
        }
    }
}

MotorFeedback MotorBase::feedback() { return m_feedback_seq.read(); }

uint32_t MotorBase::updatedAtMs() const { return m_updated_at_ms.load(std::memory_order_acquire); }

bool MotorBase::isOnline(const uint32_t timeout_ms) const {
    const uint32_t ts = m_updated_at_ms.load(std::memory_order_acquire);
    if (ts == 0U) {
        return false;
    }
    return (HAL_GetTick() - ts) <= timeout_ms;
}

ITCM_FUNC bool MotorBase::sendStdFrame(const uint32_t std_id, const uint8_t *data,
                             const uint32_t len) const {
    if (m_can_handle == nullptr || data == nullptr || len > 8U) {
        return false;
    }
    if (!__HAL_RCC_FDCAN_IS_CLK_ENABLED())
        return false;
    if (m_can_handle->State == HAL_FDCAN_STATE_ERROR)
        return false;
    if (m_can_handle->Instance->PSR & FDCAN_PSR_BO)
        return false;

    FDCAN_TxHeaderTypeDef tx_header{};
    tx_header.Identifier = std_id & 0x7FFU;
    tx_header.IdType = FDCAN_STANDARD_ID;
    tx_header.TxFrameType = FDCAN_DATA_FRAME;
    tx_header.DataLength = len_to_dlc(len);
    tx_header.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    tx_header.BitRateSwitch = FDCAN_BRS_OFF;
    tx_header.FDFormat = FDCAN_CLASSIC_CAN;
    tx_header.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    tx_header.MessageMarker = 0U;

    if (HAL_FDCAN_AddMessageToTxFifoQ(m_can_handle, &tx_header,
                                      const_cast<uint8_t *>(data)) != HAL_OK) {
        noteCanTxResult(m_can_handle, false);
        logCanTxFailure(m_can_handle, std_id);
        return false;
    }
    noteCanTxResult(m_can_handle, true);
    return true;
}

void MotorBase::updateFeedback(const float speed_rad_s, const float current_a,
                               const float torque_nm, const float position_rad,
                               const uint16_t raw_position,
                               const uint16_t raw_velocity,
                               const uint16_t raw_torque,
                               const uint8_t raw_status) {
    m_feedback_seq.manipulate(
        [=](MotorFeedback& fb) {
            fb.speed_rad_s = speed_rad_s;
            fb.current_a = current_a;
            fb.torque_nm = torque_nm;
            fb.position_rad = position_rad;
            fb.raw_position = raw_position;
            fb.raw_velocity = raw_velocity;
            fb.raw_torque = raw_torque;
            fb.raw_status = raw_status;
            ++fb.rx_count;
        });
    m_updated_at_ms.store(HAL_GetTick(), std::memory_order_release);
}

void MotorBase::setStatus(const uint16_t status) {
    m_status.store(status, std::memory_order_release);
}

uint16_t MotorBase::status() const {
    return m_status.load(std::memory_order_acquire);
}

const char* MotorBase::statusStr() const {
    switch (status()) {
    case 0:  return "Disabled";
    case 1:  return "Enabled";
    case 8:  return "Over Voltage";
    case 9:  return "Under Voltage";
    case 10: return "Over Current";
    case 11: return "MOS Over Temp";
    case 12: return "Coil Over Temp";
    case 13: return "Comm Lost";
    case 14: return "Overload";
    default: return "Unknown";
    }
}

FDCAN_HandleTypeDef *MotorBase::canHandle() const { return m_can_handle; }

uint32_t MotorBase::txStdId() const { return m_tx_std_id; }

uint32_t MotorBase::rxStdId() const { return m_rx_std_id; }

uint32_t MotorBase::dlcToLength(const uint32_t dlc) {
    switch (dlc) {
    case FDCAN_DLC_BYTES_0:
        return 0U;
    case FDCAN_DLC_BYTES_1:
        return 1U;
    case FDCAN_DLC_BYTES_2:
        return 2U;
    case FDCAN_DLC_BYTES_3:
        return 3U;
    case FDCAN_DLC_BYTES_4:
        return 4U;
    case FDCAN_DLC_BYTES_5:
        return 5U;
    case FDCAN_DLC_BYTES_6:
        return 6U;
    case FDCAN_DLC_BYTES_7:
        return 7U;
    case FDCAN_DLC_BYTES_8:
        return 8U;
    case FDCAN_DLC_BYTES_12:
        return 12U;
    case FDCAN_DLC_BYTES_16:
        return 16U;
    case FDCAN_DLC_BYTES_20:
        return 20U;
    case FDCAN_DLC_BYTES_24:
        return 24U;
    case FDCAN_DLC_BYTES_32:
        return 32U;
    case FDCAN_DLC_BYTES_48:
        return 48U;
    case FDCAN_DLC_BYTES_64:
        return 64U;
    default:
        return 0U;
    }
}

} // namespace motor

extern "C" ITCM_FUNC void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs) {
    if ((RxFifo0ITs & (FDCAN_IT_RX_FIFO0_NEW_MESSAGE
                       | FDCAN_IT_RX_FIFO0_FULL
                       | FDCAN_IT_RX_FIFO0_MESSAGE_LOST)) != 0U) {
        motor::MotorBase::dispatchFromIsr(hfdcan, RxFifo0ITs);
    }
}
