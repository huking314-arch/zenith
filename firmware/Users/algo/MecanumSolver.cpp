#include "MecanumSolver.hpp"

#include <cmath>

namespace algo
{
    namespace
    {
        bool finitePositive(const float v)
        {
            return std::isfinite(v) && v > 0.0f;
        }

        bool usable(const MecanumGeometry& g)
        {
            if (!finitePositive(g.wheel_radius_m) || !finitePositive(g.half_wheelbase_m) ||
                !finitePositive(g.half_track_m) || !finitePositive(g.max_wheel_rad_s))
                return false;
            for (const float sign : g.wheel_sign)
            {
                if (!std::isfinite(sign) || sign == 0.0f)
                    return false;
            }
            return true;
        }
    }

    MecanumSolver::MecanumSolver(const MecanumGeometry& geometry)
    {
        m_valid = setGeometry(geometry);
    }

    bool MecanumSolver::setGeometry(const MecanumGeometry& geometry)
    {
        if (!usable(geometry))
        {
            m_valid = false;
            return false;
        }
        m_geometry = geometry;
        m_valid = true;
        return true;
    }

    std::array<float, kWheelCount> MecanumSolver::solve(const ChassisTwist& cmd) const
    {
        if (!m_valid)
            return {};

        const float r = m_geometry.wheel_radius_m;
        const float arm = m_geometry.half_wheelbase_m + m_geometry.half_track_m;
        const float yaw = arm * cmd.vw_rad_s;

        // Roller geometry: the FL and RR wheels see -vy, FR and RL see +vy, and
        // yaw couples in diagonally with amplitude (lx + ly).
        std::array<float, kWheelCount> out{};
        out[kFrontLeft] = (cmd.vx_m_s - cmd.vy_m_s - yaw) / r;
        out[kFrontRight] = (cmd.vx_m_s + cmd.vy_m_s + yaw) / r;
        out[kRearLeft] = (cmd.vx_m_s + cmd.vy_m_s - yaw) / r;
        out[kRearRight] = (cmd.vx_m_s - cmd.vy_m_s + yaw) / r;

        // Proportional saturation: scale every wheel by the same factor so a
        // combined command cannot skew into a different direction.
        float peak = 0.0f;
        for (const float v : out)
        {
            const float magnitude = std::fabs(v);
            if (magnitude > peak)
                peak = magnitude;
        }
        if (peak > m_geometry.max_wheel_rad_s)
        {
            const float scale = m_geometry.max_wheel_rad_s / peak;
            for (float& v : out)
                v *= scale;
        }

        for (unsigned i = 0; i < kWheelCount; ++i)
            out[i] *= m_geometry.wheel_sign[i];
        return out;
    }

    ChassisTwist MecanumSolver::forward(const std::array<float, kWheelCount>& wheel_rad_s) const
    {
        if (!m_valid)
            return {};

        // Undo the per-wheel mounting sign first, then invert the mix.
        std::array<float, kWheelCount> w{};
        for (unsigned i = 0; i < kWheelCount; ++i)
            w[i] = wheel_rad_s[i] * m_geometry.wheel_sign[i];

        const float r = m_geometry.wheel_radius_m;
        const float arm = m_geometry.half_wheelbase_m + m_geometry.half_track_m;

        ChassisTwist out{};
        out.vx_m_s = r * (w[kFrontLeft] + w[kFrontRight] + w[kRearLeft] + w[kRearRight]) * 0.25f;
        out.vy_m_s = r * (-w[kFrontLeft] + w[kFrontRight] + w[kRearLeft] - w[kRearRight]) * 0.25f;
        out.vw_rad_s = r * (-w[kFrontLeft] + w[kFrontRight] - w[kRearLeft] + w[kRearRight]) /
                       (4.0f * arm);
        return out;
    }
}
