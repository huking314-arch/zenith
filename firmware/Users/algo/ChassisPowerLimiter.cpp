#include "ChassisPowerLimiter.hpp"

#include <algorithm>
#include <cmath>

namespace zenith::power {
namespace {
bool finite(float value) { return std::isfinite(value); }
}

ChassisPowerLimiter::ChassisPowerLimiter(const MotorPowerModelParams& params)
    : m_params(params) {}

void ChassisPowerLimiter::setParams(const MotorPowerModelParams& params) {
    m_params = params;
}

float ChassisPowerLimiter::clampCurrent(float raw_current) const {
    if (!finite(raw_current)) return 0.0f;
    const float limit = finite(m_params.maxrawcurrent)
                            ? std::max(0.0f, m_params.maxrawcurrent)
                            : 0.0f;
    return std::clamp(raw_current, -limit, limit);
}

float ChassisPowerLimiter::predictWheelPowerW(const float raw_current,
                                              const float rotor_rpm) const {
    if (!finite(raw_current) || !finite(rotor_rpm) ||
        !finite(m_params.ktorquerpm) || !finite(m_params.ki2) ||
        !finite(m_params.kw2) || !finite(m_params.cidlew))
        return 0.0f;
    const float base = m_params.ktorquerpm * raw_current * rotor_rpm +
                       m_params.ki2 * raw_current * raw_current +
                       m_params.kw2 * rotor_rpm * rotor_rpm + m_params.cidlew;
    return base;
}

float ChassisPowerLimiter::blendForTotal(float total) const {
    const float width = std::max(0.0f, m_params.segmentblendwidthw);
    const float blend = width > 0.0f
        ? std::clamp((total - m_params.segmentthresholdw) / width, 0.0f, 1.0f)
        : (total >= m_params.segmentthresholdw ? 1.0f : 0.0f);
    return blend;
}

float ChassisPowerLimiter::wheelAtBlend(float raw_current, float rotor_rpm,
                                         float base, float blend) const {
    if (blend <= 0.0f || !finite(rotor_rpm)) return base;
    const float high = m_params.ktorquerpm * raw_current * rotor_rpm +
                       m_params.highki2 * raw_current * raw_current +
                       m_params.highkw2 * rotor_rpm * rotor_rpm + m_params.highcidlew;
    return base + blend * (high - base);
}

float ChassisPowerLimiter::solveCurrent(const float rotor_rpm,
                                        const float target_power_w,
                                        const float preferred_current) const {
    if (!finite(rotor_rpm) || !finite(target_power_w) || target_power_w <= 0.0f ||
        !finite(m_params.ki2) || m_params.ki2 <= 0.0f)
        return 0.0f;

    // Only used for uncoupled low-segment requests.
    const float a = m_params.ki2;
    const float kw2 = m_params.kw2;
    const float cidle = m_params.cidlew;
    if (a <= 0.0f || !finite(a)) return 0.0f;
    const float b = m_params.ktorquerpm * rotor_rpm;
    const float c = kw2 * rotor_rpm * rotor_rpm + cidle - target_power_w;
    const float discriminant = b * b - 4.0f * a * c;
    float result = 0.0f;

    if (discriminant >= 0.0f && finite(discriminant)) {
        const float root = std::sqrt(discriminant);
        const float positive = (-b + root) / (2.0f * a);
        const float negative = (-b - root) / (2.0f * a);
        if (preferred_current > 0.0f)
            result = positive;
        else if (preferred_current < 0.0f)
            result = negative;
        else
            result = std::abs(positive) < std::abs(negative) ? positive : negative;

        // A power constraint may not reverse the requested motor direction.
        if ((preferred_current > 0.0f && result < 0.0f) ||
            (preferred_current < 0.0f && result > 0.0f))
            result = 0.0f;
    } else {
        // The quadratic has no feasible root. The vertex is the minimum-power
        // point. Keep its sign only when it agrees with the requested direction
        // so a protection limit can never reverse a motor.
        const float vertex = -b / (2.0f * a);
        if ((preferred_current > 0.0f && vertex > 0.0f) ||
            (preferred_current < 0.0f && vertex < 0.0f))
            result = vertex;
        else
            result = 0.0f;
    }
    return clampCurrent(result);
}

PowerLimitResult ChassisPowerLimiter::limit(
    const std::array<float, 4>& command_raw,
    const std::array<float, 4>& rotor_rpm,
    const float max_total_power_w) const {
    PowerLimitResult result{};
    std::array<float, 4> command{};
    std::array<float, 4> initial_power{};
    for (std::size_t i = 0; i < command.size(); ++i) {
        command[i] = clampCurrent(command_raw[i]);
        // 转速反馈无效时算不出功率，就不能放行电流（fail-safe）：直接清零。
        // 这一步必须放在 early-return 之前，否则"未超限"路径也会把满电流放过去。
        if (!finite(rotor_rpm[i]))
            command[i] = 0.0f;
    }

    // Use the signed low-model sum for segment selection, as in SC5.
    // Regeneration never offsets another wheel's draw in the final budget.
    auto positivePower = [&](const std::array<float, 4>& currents,
                             std::array<float, 4>* wheels = nullptr,
                             float* weight = nullptr) {
        std::array<float, 4> base{};
        float sum = 0.0f;
        for (std::size_t i = 0; i < currents.size(); ++i) {
            base[i] = predictWheelPowerW(currents[i], rotor_rpm[i]);
            sum += base[i];
        }
        const float blend = blendForTotal(sum);
        if (weight) *weight = blend;
        float total = 0.0f;
        for (std::size_t i = 0; i < currents.size(); ++i) {
            const float power = wheelAtBlend(currents[i], rotor_rpm[i], base[i], blend);
            if (wheels) (*wheels)[i] = power;
            if (finite(power) && power > 0.0f) total += power;
        }
        return total;
    };
    float initial_blend = 0.0f;
    result.predictedinitialpower_w = positivePower(command, &initial_power, &initial_blend);

    if (!finite(max_total_power_w) || max_total_power_w <= 0.0f) {
        result.limitedrawcurrent.fill(0.0f);
        result.predictedlimitedpower_w = positivePower(result.limitedrawcurrent);
        result.scale_factor = 0.0f;
        result.was_limited = true;
        return result;
    }

    if (result.predictedinitialpower_w <= max_total_power_w) {
        result.limitedrawcurrent = command;
        result.predictedlimitedpower_w = result.predictedinitialpower_w;
        return result;
    }

    result.was_limited = true;
    result.scale_factor = max_total_power_w / result.predictedinitialpower_w;
    result.scale_factor = std::clamp(result.scale_factor, 0.0f, 1.0f);
    for (std::size_t i = 0; i < command.size(); ++i) {
        // A shared blend couples all wheels. Search the original command ray
        // below instead of solving four independent high-segment quadratics.
        if (initial_blend > 0.0f || initial_power[i] <= 0.0f || command[i] == 0.0f) {
            result.limitedrawcurrent[i] = command[i];
            continue;
        }
        const float target = initial_power[i] * result.scale_factor;
        result.limitedrawcurrent[i] =
            std::clamp(solveCurrent(rotor_rpm[i], target, command[i]),
                       std::min(0.0f, command[i]), std::max(0.0f, command[i]));
    }

    // Re-check the nonlinear model after current inversion. A binary fallback
    // makes the result safe even when the quadratic is poorly conditioned.
    float limited_power = positivePower(result.limitedrawcurrent);
    if (limited_power > max_total_power_w) {
        std::array<float, 4> best{};
        float low = 0.0f;
        float high = 1.0f;
        for (int iteration = 0; iteration < 24; ++iteration) {
            const float factor = (low + high) * 0.5f;
            std::array<float, 4> candidate{};
            for (std::size_t i = 0; i < candidate.size(); ++i)
                candidate[i] = result.limitedrawcurrent[i] * factor;
            if (positivePower(candidate) <= max_total_power_w) {
                best = candidate;
                low = factor;
            } else {
                high = factor;
            }
        }
        result.limitedrawcurrent = best;
        limited_power = positivePower(best);
    }
    result.predictedlimitedpower_w = limited_power;
    return result;
}

} // namespace zenith::power
