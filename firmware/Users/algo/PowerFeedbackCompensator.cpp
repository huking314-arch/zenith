#include "PowerFeedbackCompensator.hpp"

#include <algorithm>
#include <cmath>

namespace zenith::power {
namespace {
bool finite(const float value) { return std::isfinite(value); }
}

PowerFeedbackCompensator::PowerFeedbackCompensator(
    const PowerFeedbackConfig& config) : m_config(config) {}

void PowerFeedbackCompensator::setConfig(const PowerFeedbackConfig& config) {
    m_config = config;
    reset();
}

void PowerFeedbackCompensator::reset() {
    m_filtered_w = 0.0f;
    m_integral_w = 0.0f;
    m_initialized = false;
}

PowerFeedbackOutput PowerFeedbackCompensator::update(
    const float base_target_w, const float measured_power_w,
    const bool feedback_valid, const bool new_feedback, const float dt_s) {
    PowerFeedbackOutput out{};
    const float base = finite(base_target_w) ? std::max(0.0f, base_target_w) : 0.0f;
    out.measured_raw_w = finite(measured_power_w) ? std::max(0.0f, measured_power_w) : 0.0f;

    if (!feedback_valid) {
        reset();
        out.effective_target_w = base;
        return out;
    }

    const float dt = (finite(dt_s) && dt_s > 0.0f) ? dt_s : 0.0f;
    if (!m_initialized) {
        m_filtered_w = out.measured_raw_w;
        m_initialized = true;
    } else if (new_feedback && dt > 0.0f) {
        const float tau = std::max(0.001f, m_config.filter_tau_s);
        const float alpha = std::clamp(dt / (tau + dt), 0.0f, 1.0f);
        m_filtered_w += alpha * (out.measured_raw_w - m_filtered_w);
    }

    out.measured_filtered_w = m_filtered_w;
    out.error_w = m_filtered_w - base;
    if (new_feedback && dt > 0.0f) {
        const float candidate = m_integral_w + m_config.ki * out.error_w * dt;
        const float limit = std::max(0.0f, m_config.correction_limit_w);
        const float candidate_correction = m_config.kp * out.error_w + candidate;
        const float candidate_target = base - candidate_correction;
        const bool at_low = candidate_target <= m_config.min_target_w && out.error_w > 0.0f;
        const bool at_high = candidate_target >= base + m_config.max_positive_correction_w && out.error_w < 0.0f;
        if (!at_low && !at_high)
            m_integral_w = std::clamp(candidate, -limit, limit);
    }

    const float correction = std::clamp(
        m_config.kp * out.error_w + m_integral_w,
        -std::max(0.0f, m_config.max_positive_correction_w),
        std::max(0.0f, m_config.correction_limit_w));
    out.correction_w = correction;
    out.integral_w = m_integral_w;
    out.effective_target_w = std::max(m_config.min_target_w, base - correction);
    out.valid = true;
    return out;
}
} // namespace zenith::power
