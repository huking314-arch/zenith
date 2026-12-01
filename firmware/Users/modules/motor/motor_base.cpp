#include "motor_base.hpp"
#include "can_detail.hpp"
#include "../logging/logging.h"
#include "FreeRTOS.h"
#include "task.h"

#include <algorithm>
#include <array>
#include <cstring>
#include <limits>

namespace motor {
namespace {

struct Entry {
    uint16_t id;
    MotorBase* motor;
};

constexpr uint32_t no_sample = std::numeric_limits<uint32_t>::max();
struct Bus {
    std::array<Entry, 32> entries{};
    uint32_t count{};
    FDCAN_HandleTypeDef* can_handle{};
    bool bus_inited{};
    uint16_t filter_min{}, filter_max{};
    CanBusDiag diag{.tx_free_min = no_sample};
    std::atomic<uint32_t> failed_id{no_sample};

    auto find(uint32_t id) {
        return std::lower_bound(entries.begin(), entries.begin() + count, id,
                                [](const Entry& e, uint32_t key) { return e.id < key; });
    }
};

constinit Bus buses[detail::bus_count]{};

Bus* context(FDCAN_HandleTypeDef* handle) {
    const auto index = detail::busIndex(handle);
    return index < detail::bus_count ? &buses[index] : nullptr;
}

bool configureFilter(FDCAN_HandleTypeDef* hfdcan, uint16_t first, uint16_t last) {
    FDCAN_FilterTypeDef filter{};
    filter.IdType = FDCAN_STANDARD_ID;
    filter.FilterIndex = 0;
    filter.FilterType = FDCAN_FILTER_RANGE;
    filter.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
    filter.FilterID1 = first;
    filter.FilterID2 = last;
    return HAL_FDCAN_ConfigFilter(hfdcan, &filter) == HAL_OK &&
           HAL_FDCAN_ConfigGlobalFilter(hfdcan, FDCAN_REJECT, FDCAN_REJECT,
                                        FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE) == HAL_OK;
}

// Coalesce failures per bus. UART logging can wait for DMA or allocate its
// mutex, so neither the control loop nor the RTOS timer service should do it.
void reportFailures(void*) {
    for (;;) {
        for (unsigned i = 0; i < detail::bus_count; ++i) {
            auto id = buses[i].failed_id.exchange(no_sample, std::memory_order_relaxed);
            if (id != no_sample)
                log_err("FDCAN%u tx fail id=0x%03lx", i + 1, static_cast<unsigned long>(id));
        }
        vTaskDelay(pdMS_TO_TICKS(100));
    }
}

void startFailureReporter() {
    static StackType_t stack[384];
    static StaticTask_t task;
    static std::atomic_flag started{};
    if (!started.test_and_set())
        xTaskCreateStatic(reportFailures, "CAN log", std::size(stack), nullptr,
                          tskIDLE_PRIORITY + 1, stack, &task);
}

} // namespace

MotorBase::MotorBase(FDCAN_HandleTypeDef* handle, uint32_t tx_id, uint32_t rx_id)
    : m_can_handle(nullptr), m_tx_std_id(tx_id), m_rx_std_id(rx_id) {
    auto* bus = context(handle);
    if (!bus || rx_id > 0x7FFU) return;

    detail::IrqGuard guard;
    auto end = bus->entries.begin() + bus->count;
    auto pos = bus->find(rx_id);
    if (end == bus->entries.end() || (pos != end && pos->id == rx_id)) return;
    std::move_backward(pos, end, end + 1);
    *pos = {static_cast<uint16_t>(rx_id), this};
    ++bus->count;
    m_can_handle = handle;
}

MotorBase::~MotorBase() {
    auto* bus = context(m_can_handle);
    if (!bus) return;

    detail::IrqGuard guard;
    auto pos = bus->find(m_rx_std_id);
    auto end = bus->entries.begin() + bus->count;
    if (pos != end && pos->motor == this) {
        std::move(pos + 1, end, pos);
        bus->entries[--bus->count] = {};
    }
}

bool MotorBase::init() { return initBus(m_can_handle); }

uint32_t MotorBase::registeredCount(FDCAN_HandleTypeDef* handle) {
    auto* bus = context(handle);
    detail::IrqGuard guard;
    return bus ? bus->count : 0;
}

bool MotorBase::initBus(FDCAN_HandleTypeDef* hfdcan) {
    auto* bus = context(hfdcan);
    if (!bus || !bus->count) return false;
    const auto first = bus->entries.front().id;
    const auto last = bus->entries[bus->count - 1].id;
    if (bus->bus_inited && hfdcan->State == HAL_FDCAN_STATE_BUSY) {
        if (bus->can_handle != hfdcan) return false;
        if (bus->filter_min == first && bus->filter_max == last) return true;
        if (HAL_FDCAN_Stop(hfdcan) != HAL_OK) return false;
    }
    bus->bus_inited = false;
    if (!configureFilter(hfdcan, first, last) || HAL_FDCAN_Start(hfdcan) != HAL_OK)
        return false;

    constexpr auto events = FDCAN_IT_RX_FIFO0_NEW_MESSAGE | FDCAN_IT_RX_FIFO0_FULL |
                            FDCAN_IT_RX_FIFO0_MESSAGE_LOST;
    if (HAL_FDCAN_ActivateNotification(hfdcan, events, 0) != HAL_OK) {
        HAL_FDCAN_Stop(hfdcan);
        return false;
    }
    bus->can_handle = hfdcan;
    bus->filter_min = first;
    bus->filter_max = last;
    bus->bus_inited = true;
    startFailureReporter();
    return true;
}

bool MotorBase::initCanBus(FDCAN_HandleTypeDef* hfdcan) {
    auto* bus = context(hfdcan);
    if (!bus || !bus->count) return false;
    if (hfdcan->State == HAL_FDCAN_STATE_BUSY && HAL_FDCAN_Stop(hfdcan) != HAL_OK)
        return false;
    bus->bus_inited = false;
    if (HAL_FDCAN_DeInit(hfdcan) != HAL_OK) return false;

    hfdcan->Init.FrameFormat = FDCAN_FRAME_CLASSIC;
    hfdcan->Init.NominalPrescaler = 5;
    hfdcan->Init.NominalSyncJumpWidth = 1;
    hfdcan->Init.NominalTimeSeg1 = 15;
    hfdcan->Init.NominalTimeSeg2 = 4;
    return HAL_FDCAN_Init(hfdcan) == HAL_OK && initBus(hfdcan);
}

void MotorBase::logCanTxFailure(FDCAN_HandleTypeDef* handle, uint32_t std_id) {
    auto* bus = context(handle);
    if (bus) bus->failed_id.store(std_id, std::memory_order_relaxed);
}

ITCM_FUNC void MotorBase::noteCanTxResult(FDCAN_HandleTypeDef* handle, bool ok) {
    auto* bus = context(handle);
    if (!bus) return;
    detail::IrqGuard guard;
    auto& d = bus->diag;
    if (ok) ++d.tx_ok;
    else ++d.tx_fail;
    if (__HAL_RCC_FDCAN_IS_CLK_ENABLED()) {
        d.tx_free_min = std::min(d.tx_free_min, HAL_FDCAN_GetTxFifoFreeLevel(handle));
    }
}

CanBusDiag MotorBase::snapshotCanBusDiag(FDCAN_HandleTypeDef* handle, bool reset) {
    auto* bus = context(handle);
    if (!bus) return {};
    CanBusDiag out;
    {
        detail::IrqGuard guard;
        out = bus->diag;
        if (reset) {
            bus->diag = {};
            bus->diag.tx_free_min = no_sample;
        }
    }
    if (out.tx_free_min == no_sample) out.tx_free_min = 0;
    out.hal_state = HAL_FDCAN_GetState(handle);
    out.hal_error = HAL_FDCAN_GetError(handle);
    if (!__HAL_RCC_FDCAN_IS_CLK_ENABLED()) return out;

    out.tx_free_now = HAL_FDCAN_GetTxFifoFreeLevel(handle);
    out.rx_fifo0_fill_now = HAL_FDCAN_GetRxFifoFillLevel(handle, FDCAN_RX_FIFO0);
    FDCAN_ProtocolStatusTypeDef ps{};
    if (HAL_FDCAN_GetProtocolStatus(handle, &ps) == HAL_OK) {
        out.lec = ps.LastErrorCode;
        out.dlec = ps.DataLastErrorCode;
        out.activity = ps.Activity;
        out.error_passive = ps.ErrorPassive;
        out.warning = ps.Warning;
        out.bus_off = ps.BusOff;
    }
    FDCAN_ErrorCountersTypeDef ec{};
    if (HAL_FDCAN_GetErrorCounters(handle, &ec) == HAL_OK) {
        out.tx_error_cnt = ec.TxErrorCnt;
        out.rx_error_cnt = ec.RxErrorCnt;
    }
    return out;
}

ITCM_FUNC void MotorBase::dispatchFromIsr(FDCAN_HandleTypeDef* hfdcan, uint32_t events) {
    auto* bus = context(hfdcan);
    if (!bus) return;
    auto& d = bus->diag;
    ++d.rx_irq;
    if (events & FDCAN_IT_RX_FIFO0_FULL) ++d.rx_fifo0_full_evt;
    if (events & FDCAN_IT_RX_FIFO0_MESSAGE_LOST) ++d.rx_fifo0_lost_evt;

    FDCAN_RxHeaderTypeDef rx{};
    // HAL copies the full wire DLC, even when a Classic sender uses a DLC above 8.
    uint8_t data[64];
    while (auto fill = HAL_FDCAN_GetRxFifoFillLevel(hfdcan, FDCAN_RX_FIFO0)) {
        d.rx_fifo0_fill_max = std::max(d.rx_fifo0_fill_max, fill);
        if (HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0, &rx, data) != HAL_OK) break;
        ++d.rx_msg;
        if (rx.IdType != FDCAN_STANDARD_ID || rx.RxFrameType != FDCAN_DATA_FRAME ||
            rx.FDFormat != FDCAN_CLASSIC_CAN) {
            ++d.rx_nonstd;
            continue;
        }
        auto pos = bus->find(rx.Identifier);
        if (pos == bus->entries.begin() + bus->count || pos->id != rx.Identifier) {
            ++d.rx_unknown;
            continue;
        }
        pos->motor->onCanRx(data, std::min(rx.DataLength, uint32_t{8}));
    }
}

ITCM_FUNC bool MotorBase::sendClassicFrame(FDCAN_HandleTypeDef* handle, uint32_t std_id,
                                           const uint8_t* data, uint32_t len) {
    if (!context(handle)) return false;
    bool ok = false;
    if (data && len <= 8U && std_id <= 0x7FFU && __HAL_RCC_FDCAN_IS_CLK_ENABLED() &&
        handle->State != HAL_FDCAN_STATE_ERROR && !(handle->Instance->PSR & FDCAN_PSR_BO)) {
        FDCAN_TxHeaderTypeDef tx{};
        tx.Identifier = std_id;
        tx.IdType = FDCAN_STANDARD_ID;
        tx.TxFrameType = FDCAN_DATA_FRAME;
        tx.DataLength = len; // H7 HAL uses unshifted DLC values.
        tx.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
        tx.BitRateSwitch = FDCAN_BRS_OFF;
        tx.FDFormat = FDCAN_CLASSIC_CAN;
        tx.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
        // HAL loads whole words, including the tail of short payloads.
        uint8_t padded[8]{};
        std::memcpy(padded, data, len);
        detail::IrqGuard guard;
        ok = HAL_FDCAN_AddMessageToTxFifoQ(handle, &tx, padded) == HAL_OK;
    }
    noteCanTxResult(handle, ok);
    if (!ok) logCanTxFailure(handle, std_id);
    return ok;
}

ITCM_FUNC bool MotorBase::sendStdFrame(uint32_t id, const uint8_t* data, uint32_t len) const {
    return sendClassicFrame(m_can_handle, id, data, len);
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

void MotorBase::setFeedbackPosition(float position_rad) {
    m_feedback_seq.manipulate([position_rad](MotorFeedback& fb) { fb.position_rad = position_rad; });
}

void MotorBase::setStatus(const uint16_t status) {
    m_status.store(status, std::memory_order_release);
}

uint16_t MotorBase::status() const {
    return m_status.load(std::memory_order_acquire);
}

const char* MotorBase::statusStr() const { return "Unknown"; }

FDCAN_HandleTypeDef *MotorBase::canHandle() const { return m_can_handle; }

uint32_t MotorBase::txStdId() const { return m_tx_std_id; }

uint32_t MotorBase::rxStdId() const { return m_rx_std_id; }

} // namespace motor

extern "C" ITCM_FUNC void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs) {
    if ((RxFifo0ITs & (FDCAN_IT_RX_FIFO0_NEW_MESSAGE
                       | FDCAN_IT_RX_FIFO0_FULL
                       | FDCAN_IT_RX_FIFO0_MESSAGE_LOST)) != 0U) {
        motor::MotorBase::dispatchFromIsr(hfdcan, RxFifo0ITs);
    }
}
