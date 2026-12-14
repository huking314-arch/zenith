#pragma once

namespace zenith::power {

struct PowerFeedbackConfig {
    float kp{0.0f};
    float ki{0.0f};
    float filter_tau_s{0.15f};
    float correction_limit_w{0.0f};
    float min_target_w{0.0f};
    float max_positive_correction_w{0.0f};
};

struct PowerFeedbackOutput {
    float measured_raw_w{};
    float measured_filtered_w{};
    float error_w{};
    float correction_w{};
    float effective_target_w{};
    float integral_w{};
    bool valid{};
};

class PowerFeedbackCompensator {
public:
    explicit PowerFeedbackCompensator(const PowerFeedbackConfig& config = {});

    void setConfig(const PowerFeedbackConfig& config);
    [[nodiscard]] const PowerFeedbackConfig& config() const { return m_config; }
    void reset();

    [[nodiscard]] PowerFeedbackOutput update(float base_target_w,
                                              float measured_power_w,
                                              bool feedback_valid,
                                              bool new_feedback,
                                              float dt_s);

private:
    PowerFeedbackConfig m_config;
    float m_filtered_w{};
    float m_integral_w{};
    bool m_initialized{};
};

} // namespace zenith::power
