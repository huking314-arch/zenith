#ifndef INC_4PI_MOTOR_BASE_HPP
#define INC_4PI_MOTOR_BASE_HPP

#include <array>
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
    MotorBase(FDCAN_HandleTypeDef *can_handle, uint32_t tx_std_id,
              uint32_t rx_std_id);
    virtual ~MotorBase();

    bool init();

    virtual bool enable() = 0;
    virtual bool disable() = 0;
    virtual bool setSpeedRadPerSec(float speed_rad_s) = 0;
    virtual void poll() {}
    virtual void onCanRx(const uint8_t *data, uint32_t len) {}

    [[nodiscard]] MotorFeedback feedback();
    [[nodiscard]] uint32_t updatedAtMs() const;
    [[nodiscard]] bool isOnline(uint32_t timeout_ms = 500) const;
    [[nodiscard]] uint16_t status() const;
    [[nodiscard]] const char* statusStr() const;

    static bool initBus(FDCAN_HandleTypeDef *hfdcan);
    static bool initCanBus(FDCAN_HandleTypeDef *hfdcan);
    static void dispatchFromIsr(FDCAN_HandleTypeDef *hfdcan, uint32_t rx_fifo0_its);
    static void logCanTxFailure(FDCAN_HandleTypeDef *handle, uint32_t std_id);
    static void noteCanTxResult(FDCAN_HandleTypeDef *handle, bool ok);
    static CanBusDiag snapshotCanBusDiag(bool reset);

  protected:
    [[nodiscard]] bool sendStdFrame(uint32_t std_id, const uint8_t *data,
                                    uint32_t len) const;
    void updateFeedback(float speed_rad_s, float current_a, float torque_nm,
                        float position_rad, uint16_t raw_position = 0,
                        uint16_t raw_velocity = 0, uint16_t raw_torque = 0,
                        uint8_t raw_status = 0);
    void setStatus(uint16_t status);

    [[nodiscard]] FDCAN_HandleTypeDef *canHandle() const;
    [[nodiscard]] uint32_t txStdId() const;
    [[nodiscard]] uint32_t rxStdId() const;

    static uint32_t dlcToLength(uint32_t dlc);

  private:
    FDCAN_HandleTypeDef *m_can_handle;
    uint32_t m_tx_std_id;
    uint32_t m_rx_std_id;
    SeqBuf<MotorFeedback> m_feedback_seq;
    std::atomic<uint32_t> m_updated_at_ms{0};
    std::atomic<uint16_t> m_status{0};

    static inline std::array<MotorBase*, 128> s_registry{};
    static inline FDCAN_HandleTypeDef* s_can_handle = nullptr;
    static inline bool s_bus_inited = false;
};

} // namespace motor

#endif // INC_4PI_MOTOR_BASE_HPP
