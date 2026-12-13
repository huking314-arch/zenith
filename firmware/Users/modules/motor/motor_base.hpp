#ifndef INC_4PI_MOTOR_BASE_HPP
#define INC_4PI_MOTOR_BASE_HPP

#include <atomic>
#include <cstdint>
#include <main.h>
#include "../../utility/SeqBuf.hpp"

namespace motor {

struct MotorFeedback {
    float speed_rad_s;
    float current_a;
    float torque_nm;
    float position_rad;
    uint16_t raw_position;
    uint16_t raw_velocity;
    uint16_t raw_torque;
    uint8_t raw_status;
    uint32_t rx_count;
};

struct CanBusDiag {
    uint32_t tx_ok;
    uint32_t tx_fail;
    uint32_t tx_free_min;
    uint32_t tx_free_now;
    uint32_t rx_irq;
    uint32_t rx_msg;
    uint32_t rx_nonstd;
    uint32_t rx_unknown;
    uint32_t rx_fifo0_fill_max;
    uint32_t rx_fifo0_fill_now;
    uint32_t rx_fifo0_full_evt;
    uint32_t rx_fifo0_lost_evt;
    uint32_t hal_error;
    uint32_t hal_state;
    uint32_t lec;
    uint32_t dlec;
    uint32_t activity;
    uint32_t error_passive;
    uint32_t warning;
    uint32_t bus_off;
    uint32_t tx_error_cnt;
    uint32_t rx_error_cnt;
};

class MotorBase {
  public:
    /// Runs in FDCAN RX ISR context: no logging, no allocation, no blocking calls.
    using RxCallback = void (*)(void* context, const uint8_t* data, uint32_t len);
    MotorBase(FDCAN_HandleTypeDef *can_handle, uint32_t tx_std_id,
              uint32_t rx_std_id);
    virtual ~MotorBase();

    bool init();

    virtual bool enable() = 0;
    virtual bool disable() = 0;
    virtual bool setSpeedRadPerSec(float speed_rad_s) = 0;
    virtual void poll() {}
    virtual void onCanRx(const uint8_t *, uint32_t) {}

    [[nodiscard]] MotorFeedback feedback();
    [[nodiscard]] uint32_t updatedAtMs() const;
    [[nodiscard]] bool isOnline(uint32_t timeout_ms = 500) const;
    [[nodiscard]] uint16_t status() const;
    [[nodiscard]] virtual const char* statusStr() const;

    /// After CubeMX initializes the handle, construct all motors before calling initBus.
    /// Each RX standard ID must be unique on its bus (up to 32 motors).
    /// Stop RX and control before destroying motors.
    static bool initBus(FDCAN_HandleTypeDef *hfdcan);
    static bool initCanBus(FDCAN_HandleTypeDef *hfdcan);
    /// Must be called before initBus: the hardware filter range is fixed there.
    static bool registerRxCallback(FDCAN_HandleTypeDef* hfdcan, uint32_t rx_std_id,
                                   RxCallback callback, void* context);
    static bool unregisterRxCallback(FDCAN_HandleTypeDef* hfdcan, uint32_t rx_std_id,
                                     RxCallback callback, void* context);
    /// Total registered RX ids (motors + callbacks).
    static uint32_t registeredCount(FDCAN_HandleTypeDef *hfdcan);
    static uint32_t registeredMotorCount(FDCAN_HandleTypeDef *hfdcan);
    static uint32_t registeredCallbackCount(FDCAN_HandleTypeDef *hfdcan);
    /// 该总线是否曾经收到过帧，仅用于诊断；不改变发送语义。
    [[nodiscard]] static bool rxSeen(FDCAN_HandleTypeDef *hfdcan);
    /// 发送保护：guard_ms 内这条总线一帧都不发（含 0x001 等非电机帧）。
    /// 用于冷启动与 bus-off 恢复后，避免"无人 ACK → 错误帧 → bus-off"。
    /// 保护期内收到任意一帧反馈会提前解除。
    static void armTxGuard(FDCAN_HandleTypeDef* hfdcan, uint32_t guard_ms);
    /// bus-off 恢复后调用：按连续重启次数做指数退避，返回实际生效的毫秒数。
    static uint32_t armTxGuardAfterRestart(FDCAN_HandleTypeDef* hfdcan, uint32_t base_ms);
    /// 距离发送保护解除还剩多少毫秒（0 = 已解除），用于 can_diag 观测。
    [[nodiscard]] static uint32_t txGuardLeftMs(FDCAN_HandleTypeDef* hfdcan);
    static bool sendClassicFrame(FDCAN_HandleTypeDef *hfdcan, uint32_t std_id,
                                 const uint8_t *data, uint32_t len);
    static void dispatchFromIsr(FDCAN_HandleTypeDef *hfdcan, uint32_t rx_fifo0_its);
    static void logCanTxFailure(FDCAN_HandleTypeDef *handle, uint32_t std_id);
    static void noteCanTxResult(FDCAN_HandleTypeDef *handle, bool ok);
    static CanBusDiag snapshotCanBusDiag(FDCAN_HandleTypeDef *hfdcan, bool reset = false);

  protected:
    [[nodiscard]] bool sendStdFrame(uint32_t std_id, const uint8_t *data,
                                    uint32_t len) const;
    void updateFeedback(float speed_rad_s, float current_a, float torque_nm,
                        float position_rad, uint16_t raw_position = 0,
                        uint16_t raw_velocity = 0, uint16_t raw_torque = 0,
                        uint8_t raw_status = 0);
    void setFeedbackPosition(float position_rad);
    void setStatus(uint16_t status);

    [[nodiscard]] FDCAN_HandleTypeDef *canHandle() const;
    [[nodiscard]] uint32_t txStdId() const;
    [[nodiscard]] uint32_t rxStdId() const;

  private:
    FDCAN_HandleTypeDef *m_can_handle;
    uint32_t m_tx_std_id;
    uint32_t m_rx_std_id;
    SeqBuf<MotorFeedback> m_feedback_seq;
    std::atomic<uint32_t> m_updated_at_ms{0};
    std::atomic<uint16_t> m_status{0};
};

} // namespace motor

#endif // INC_4PI_MOTOR_BASE_HPP
