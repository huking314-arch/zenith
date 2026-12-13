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
    MotorBase::RxCallback callback;
    void* context;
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
    // 总线上是否曾经收到过帧，仅作为诊断观测。不能用它阻止发送：
    // 某些设备必须先收到主控帧才会开始反馈，发送和接收不能互相等待。
    std::atomic<bool> rx_seen{false};
    // 发送保护窗口：这个时刻之前一律不发帧（覆盖 0x200/0x1FF/0x001 等所有帧）。
    // 冷启动时 C620 还没上电，发出去没人 ACK，每帧都会产生错误帧把 TEC 顶到
    // bus-off；bus-off 恢复后同样要重新等待，否则立刻又撞回去。
    std::atomic<uint32_t> tx_ready_at_ms{0};
    // 连续 bus-off 重启计数，用于指数退避（1x/2x/4x/8x，封顶 5 s）。
    std::atomic<uint32_t> restart_count{0};
    // 基础保护时长（ms）。收到任意一帧反馈会提前解除。
    static constexpr uint32_t kTxGuardBaseMs = 500;
    static constexpr uint32_t kTxGuardMaxMs  = 5000;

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
    *pos = {static_cast<uint16_t>(rx_id), this, nullptr, nullptr};
    ++bus->count;
    m_can_handle = handle;
}

bool MotorBase::registerRxCallback(FDCAN_HandleTypeDef* handle, uint32_t rx_std_id,
                                   RxCallback callback, void* callback_context) {
    auto* bus = context(handle);
    if (!bus || !callback || rx_std_id > 0x7FFU) return false;
    // 滤波器在 initBus 里按当时的 ID 集合固化，之后注册的收不到帧，直接拒绝
    if (bus->bus_inited) return false;
    detail::IrqGuard guard;
    auto end = bus->entries.begin() + bus->count;
    auto pos = bus->find(rx_std_id);
    if (end == bus->entries.end() || (pos != end && pos->id == rx_std_id)) return false;
    std::move_backward(pos, end, end + 1);
    *pos = {static_cast<uint16_t>(rx_std_id), nullptr, callback, callback_context};
    ++bus->count;
    return true;
}

bool MotorBase::unregisterRxCallback(FDCAN_HandleTypeDef* handle, uint32_t rx_std_id,
                                     RxCallback callback, void* callback_context) {
    auto* bus = context(handle);
    if (!bus || !callback) return false;
    if (bus->bus_inited) return false;   // 改表也改不了已经配好的滤波器
    detail::IrqGuard guard;
    auto pos = bus->find(rx_std_id);
    auto end = bus->entries.begin() + bus->count;
    if (pos == end || pos->id != rx_std_id || pos->motor ||
        pos->callback != callback || pos->context != callback_context)
        return false;
    std::move(pos + 1, end, pos);
    bus->entries[--bus->count] = {};
    return true;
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

uint32_t MotorBase::registeredMotorCount(FDCAN_HandleTypeDef* handle) {
    auto* bus = context(handle);
    if (!bus) return 0;
    detail::IrqGuard guard;
    uint32_t n = 0;
    for (uint32_t i = 0; i < bus->count; ++i)
        if (bus->entries[i].motor) ++n;
    return n;
}

uint32_t MotorBase::registeredCallbackCount(FDCAN_HandleTypeDef* handle) {
    auto* bus = context(handle);
    if (!bus) return 0;
    detail::IrqGuard guard;
    uint32_t n = 0;
    for (uint32_t i = 0; i < bus->count; ++i)
        if (!bus->entries[i].motor && bus->entries[i].callback) ++n;
    return n;
}

bool MotorBase::rxSeen(FDCAN_HandleTypeDef* handle) {
    auto* bus = context(handle);
    return bus && bus->rx_seen.load(std::memory_order_relaxed);
}

void MotorBase::armTxGuard(FDCAN_HandleTypeDef* handle, uint32_t guard_ms) {
    auto* bus = context(handle);
    if (!bus) return;
    if (guard_ms > Bus::kTxGuardMaxMs) guard_ms = Bus::kTxGuardMaxMs;
    bus->tx_ready_at_ms.store(HAL_GetTick() + guard_ms, std::memory_order_relaxed);
}

uint32_t MotorBase::armTxGuardAfterRestart(FDCAN_HandleTypeDef* handle, uint32_t base_ms) {
    auto* bus = context(handle);
    if (!bus) return 0;
    if (base_ms == 0) base_ms = Bus::kTxGuardBaseMs;

    // 1x / 2x / 4x / 8x，封顶 kTxGuardMaxMs。
    const uint32_t n     = bus->restart_count.fetch_add(1U, std::memory_order_relaxed);
    const uint32_t shift = (n > 3U) ? 3U : n;
    uint32_t guard = base_ms << shift;
    if (guard > Bus::kTxGuardMaxMs) guard = Bus::kTxGuardMaxMs;

    bus->tx_ready_at_ms.store(HAL_GetTick() + guard, std::memory_order_relaxed);
    return guard;
}

uint32_t MotorBase::txGuardLeftMs(FDCAN_HandleTypeDef* handle) {
    auto* bus = context(handle);
    if (!bus) return 0;
    const uint32_t ready_at = bus->tx_ready_at_ms.load(std::memory_order_relaxed);
    if (ready_at == 0) return 0;
    const int32_t left = static_cast<int32_t>(ready_at - HAL_GetTick());
    return (left > 0) ? static_cast<uint32_t>(left) : 0U;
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
    // 冷启动保护：电调还没上电时不发帧，避免无人 ACK 把 TEC 顶到 bus-off。
    // 收到第一帧反馈会提前解除（热重启几乎无延迟）。
    bus->restart_count.store(0, std::memory_order_relaxed);
    bus->tx_ready_at_ms.store(HAL_GetTick() + Bus::kTxGuardBaseMs,
                              std::memory_order_relaxed);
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
        bus->rx_seen.store(true, std::memory_order_relaxed);
        // 收到帧说明总线上有活节点（能发成功就说明 ACK 正常）：
        // 提前解除发送保护，并把 bus-off 退避计数清零。
        bus->tx_ready_at_ms.store(0, std::memory_order_relaxed);
        bus->restart_count.store(0, std::memory_order_relaxed);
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
        const auto len = std::min(rx.DataLength, uint32_t{8});
        if (pos->motor)
            pos->motor->onCanRx(data, len);
        else if (pos->callback)
            pos->callback(pos->context, data, len);
    }
}

ITCM_FUNC bool MotorBase::sendClassicFrame(FDCAN_HandleTypeDef* handle, uint32_t std_id,
                                           const uint8_t* data, uint32_t len) {
    auto* bus = context(handle);
    if (!bus) return false;
    // 冷启动 / bus-off 恢复后的保护窗口内一律不发（含 0x001 等非电机帧）：
    // 电调还没上电时发帧无人 ACK，会产生错误帧把 TEC 顶到 bus-off。
    // 静默返回，不计 tx_fail、不打印，避免把日志刷爆。
    const uint32_t ready_at = bus->tx_ready_at_ms.load(std::memory_order_relaxed);
    if (ready_at != 0U && static_cast<int32_t>(HAL_GetTick() - ready_at) < 0)
        return false;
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
