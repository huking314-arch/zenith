#include "dji_m3508.hpp"
#include "can_detail.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>

namespace motor {
namespace {
constexpr uint32_t low_group_id = 0x200;
constexpr uint32_t high_group_id = 0x1FF;
constexpr int16_t current_limit = 16384;
constexpr float amps_per_count = 20.0f / current_limit;
constexpr int ticks_per_turn = 8192;
constexpr double tau = 2.0 * std::numbers::pi;

uint16_t readBe16(const uint8_t* p) {
    return static_cast<uint16_t>((p[0] << 8) | p[1]);
}

bool validConfig(const DjiM3508Config& config) {
    return config.esc_id >= 1 && config.esc_id <= 8 &&
           std::isfinite(config.gear_ratio) && config.gear_ratio > 0.0f;
}
}

DjiM3508Motor::Group* DjiM3508Motor::groupFor(FDCAN_HandleTypeDef* handle, uint32_t id) {
    static constinit Group groups[detail::bus_count][2]{};
    const auto bus = detail::busIndex(handle);
    if (bus == detail::bus_count || (id != low_group_id && id != high_group_id))
        return nullptr;
    return &groups[bus][id == high_group_id];
}

DjiM3508Motor::DjiM3508Motor(FDCAN_HandleTypeDef* handle, const DjiM3508Config& config)
    : MotorBase(validConfig(config) ? handle : nullptr,
                config.esc_id <= 4 ? low_group_id : high_group_id, 0x200U + config.esc_id),
      m_group(groupFor(canHandle(), txStdId())), m_slot((config.esc_id - 1U) & 3U),
      m_gear_ratio(config.gear_ratio), m_torque_constant(config.torque_constant_nm_per_a),
      m_velocity_pid(config.vel_pid),
      m_current_pid({.Kp = 0.5f, .Ki = 0.0f, .Kd = 0.0f, .MaxOutput = 10.0f,
                     .Deadband = 0.0f, .IntegralLimit = 5.0f}),
      m_base_max_output(config.vel_pid.MaxOutput),
      m_base_integral_limit(config.vel_pid.IntegralLimit) {
    if (m_group) m_group->registered.fetch_or(1U << m_slot);
}

DjiM3508Motor::~DjiM3508Motor() {
    if (!m_group) return;
    disable();
    m_group->registered.fetch_and(static_cast<uint8_t>(~(1U << m_slot)));
}

void DjiM3508Motor::trackAngle(uint16_t angle) {
    if (!m_has_angle) {
        m_total_ticks = angle;
        m_has_angle = true;
        if (m_zero_on_first_sample) m_origin_ticks = angle;
    } else {
        int delta = angle - m_last_raw_angle;
        if (delta > ticks_per_turn / 2) delta -= ticks_per_turn;
        else if (delta < -ticks_per_turn / 2) delta += ticks_per_turn;
        m_total_ticks += delta;
    }
    m_last_raw_angle = angle;
}

ITCM_FUNC void DjiM3508Motor::onCanRx(const uint8_t* data, uint32_t len) {
    if (!data || len < 8U || !m_group) return;
    const auto angle = readBe16(data);
    if (angle >= ticks_per_turn) return;
    const auto rpm = static_cast<int16_t>(readBe16(data + 2));
    const auto raw_current = static_cast<int16_t>(readBe16(data + 4));
    trackAngle(angle);
    const float position = static_cast<float>(
        (m_total_ticks - m_origin_ticks) * (tau / ticks_per_turn) / m_gear_ratio + m_origin_rad);
    const float speed = rpm * static_cast<float>(tau / 60.0) / m_gear_ratio;
    const float current = raw_current * amps_per_count;
    updateFeedback(speed, current, current * m_torque_constant, position, angle,
                   static_cast<uint16_t>(rpm), static_cast<uint16_t>(raw_current), data[7]);
    m_extended.write({m_total_ticks, angle, rpm, raw_current, data[6], static_cast<C620Error>(data[7])});
    setStatus(data[7]);
}

void DjiM3508Motor::resetZero(float position_rad) {
    detail::IrqGuard guard;
    m_origin_ticks = m_total_ticks;
    m_origin_rad = position_rad;
    m_zero_on_first_sample = !m_has_angle;
    setFeedbackPosition(position_rad);
}

DjiM3508ExtendedFeedback DjiM3508Motor::extendedFeedback() { return m_extended.read(); }

const char* DjiM3508Motor::statusStr() const {
    switch (static_cast<C620Error>(status())) {
    case C620Error::Ok:          return "OK";
    case C620Error::EepromFail:  return "Motor EEPROM inaccessible";
    case C620Error::OverVoltage: return "ESC overvoltage";
    case C620Error::PhaseLost:   return "Motor phase disconnected";
    case C620Error::EncoderLost: return "Encoder signal lost";
    case C620Error::OverTemp180: return "Motor temperature critical (180 C)";
    case C620Error::CalibFail:   return "Calibration failed";
    case C620Error::OverHeat125: return "Motor overheating (125 C)";
    default:                     return "Unknown";
    }
}

bool DjiM3508Motor::enable() {
    if (!m_group) return false;
    m_enabled.store(true);
    return true;
}

bool DjiM3508Motor::disable() {
    detail::IrqGuard guard;
    m_enabled.store(false);
    if (m_group) m_group->slots[m_slot].store(0);
    m_velocity_pid.reset();
    m_current_pid.reset();
    return m_group != nullptr;
}

bool DjiM3508Motor::isEnabled() const { return m_enabled.load(); }

void DjiM3508Motor::setCurrentRaw(int16_t raw) {
    if (!m_group) return;
    const auto command = std::clamp<int>(raw, -current_limit, current_limit);
    detail::IrqGuard guard;
    m_group->slots[m_slot].store(isEnabled() ? command : 0);
}

void DjiM3508Motor::setCurrentA(float amps) {
    const float limited = std::isnan(amps) ? 0.0f : std::clamp(amps, -20.0f, 20.0f);
    setCurrentRaw(static_cast<int16_t>(limited / amps_per_count));
}

bool DjiM3508Motor::setSpeedRadPerSec(float speed_rad_s) {
    if (!m_group || !std::isfinite(speed_rad_s)) return false;
    m_target_speed_rad_s.store(speed_rad_s);
    return true;
}

void DjiM3508Motor::updateVelocityControl(float dt_s) {
    if (!isEnabled() || !(dt_s > 0.0f) || !std::isfinite(dt_s)) {
        setCurrentRaw(0);
        m_velocity_pid.reset();
        return;
    }
    setCurrentA(m_velocity_pid.compute<false>(m_target_speed_rad_s.load(), feedback().speed_rad_s, dt_s));
}

void DjiM3508Motor::setVelocityGains(float kp, float ki, float kd) {
    if (!std::isfinite(kp) || !std::isfinite(ki) || !std::isfinite(kd)) return;
    detail::IrqGuard guard;
    m_velocity_pid.Kp = std::clamp(kp, 0.0f, 100.0f);
    m_velocity_pid.Ki = std::clamp(ki, 0.0f, 100.0f);
    m_velocity_pid.Kd = std::clamp(kd, 0.0f, 100.0f);
    m_velocity_pid.reset();
}

void DjiM3508Motor::setVelocityLimits(float integral_limit, float max_output) {
    if (!std::isfinite(integral_limit) || !std::isfinite(max_output)) return;
    detail::IrqGuard guard;
    m_base_integral_limit = std::clamp(integral_limit, 0.0f, 100.0f);
    m_base_max_output = std::clamp(max_output, 0.0f, 20.0f);
    m_velocity_pid.IntegralLimitVal = m_base_integral_limit;
    m_velocity_pid.MaxOutputVal = m_base_max_output;
    m_velocity_pid.reset();
}

void DjiM3508Motor::setCurrentGains(float kp, float ki, float kd) {
    if (!std::isfinite(kp) || !std::isfinite(ki) || !std::isfinite(kd)) return;
    detail::IrqGuard guard;
    m_current_pid.Kp = std::clamp(kp, 0.0f, 100.0f);
    m_current_pid.Ki = std::clamp(ki, 0.0f, 100.0f);
    m_current_pid.Kd = std::clamp(kd, 0.0f, 100.0f);
    m_current_pid.reset();
}

void DjiM3508Motor::setLoopMode(LoopMode mode) {
    detail::IrqGuard guard;
    if (mode == m_loop_mode) return;
    m_loop_mode = mode;
    m_velocity_pid.reset();
    m_current_pid.reset();
}

void DjiM3508Motor::updateControl(float dt_s) {
    if (!isEnabled() || !(dt_s > 0.0f) || !std::isfinite(dt_s)) {
        setCurrentRaw(0);
        m_velocity_pid.reset();
        m_current_pid.reset();
        return;
    }

    const auto fb = feedback();
    float command_a = 0.0f;
    switch (m_loop_mode) {
    case LoopMode::speed_current: {
        const float current_target =
            m_velocity_pid.compute<false>(m_target_speed_rad_s.load(), fb.speed_rad_s, dt_s);
        command_a = m_current_pid.compute<false>(current_target, fb.current_a, dt_s);
        break;
    }
    default:
        command_a = m_velocity_pid.compute<false>(m_target_speed_rad_s.load(), fb.speed_rad_s, dt_s);
        break;
    }
    setCurrentA(command_a);
}

void DjiM3508Motor::resetControl() {
    m_velocity_pid.reset();
    m_current_pid.reset();
}

void DjiM3508Motor::applyVelocityCap(float cap_a) {
    // 收紧输出上限，并同时收紧积分上限到 min(基准积分限幅, |cap_a|)。
    // 关键：积分限幅必须用**自己的基准**，不能被 MaxOutput 的 10 A 覆盖掉
    // 调好的 5 A（否则稳态误差累积更多，松手后更容易超调）。
    // 不 reset、不动 ITerm。
    if (!std::isfinite(cap_a) || cap_a < 0.0f) {
        m_velocity_pid.MaxOutputVal     = m_base_max_output;
        m_velocity_pid.IntegralLimitVal = m_base_integral_limit;
        return;
    }
    const float capped = std::min(cap_a, m_base_max_output);
    m_velocity_pid.MaxOutputVal     = capped;
    m_velocity_pid.IntegralLimitVal = std::min(m_base_integral_limit, capped);
}

float DjiM3508Motor::computeCurrentA(float dt_s, bool freeze_integral) {
    if (!isEnabled() || !(dt_s > 0.0f) || !std::isfinite(dt_s))
        return 0.0f;
    const auto fb = feedback();
    // Freeze the integral accumulator while the previous cycle was power
    // limited. The PID implementation has no conditional-integrator API, so
    // temporarily removing Ki preserves P/D state without allowing windup.
    const float ki = m_velocity_pid.Ki;
    if (freeze_integral) m_velocity_pid.Ki = 0.0f;
    const float output =
        m_velocity_pid.compute<false>(m_target_speed_rad_s.load(), fb.speed_rad_s, dt_s);
    if (freeze_integral) m_velocity_pid.Ki = ki;
    return output;
}

void DjiM3508Motor::commitCurrentA(float amps) {
    setCurrentA(amps);
}

bool DjiM3508Motor::flushGroup(FDCAN_HandleTypeDef* handle, uint32_t tx_std_id) {
    auto* group = groupFor(handle, tx_std_id);
    if (!group) return false;
    uint8_t data[8];
    for (unsigned i = 0; i < group->slots.size(); ++i) {
        const auto raw = static_cast<uint16_t>(group->slots[i].load());
        data[2 * i] = static_cast<uint8_t>(raw >> 8);
        data[2 * i + 1] = static_cast<uint8_t>(raw);
    }
    return sendClassicFrame(handle, tx_std_id, data, sizeof(data));
}

bool DjiM3508Motor::flushBus(FDCAN_HandleTypeDef* handle) {
    if (detail::busIndex(handle) == detail::bus_count) return false;
    bool ok = true;
    for (auto id : {low_group_id, high_group_id}) {
        if (groupFor(handle, id)->registered.load() && !flushGroup(handle, id)) ok = false;
    }
    return ok;
}

}
