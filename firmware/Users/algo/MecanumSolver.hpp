#pragma once

#include <array>

// Mecanum wheel kinematics.
//
// Pure algorithm: no HAL, no FreeRTOS, no CAN, no global mutable state. Given the
// same geometry and the same command the result is bit-for-bit identical, which
// is what lets the determinism cases run on target (and on a host) unchanged.
//
// Frame conventions (SI units, right-handed):
//   +X forward, +Y to the left, +Z up.
//   vw (yaw rate) positive turns counter-clockwise seen from above.
//   Wheel order is fixed: [0]=front-left, [1]=front-right, [2]=rear-left,
//   [3]=rear-right. Wheel speeds are output-shaft rad/s (gearbox already
//   applied), positive meaning "drives the chassis forward".
namespace algo
{
    enum WheelIndex : unsigned
    {
        kFrontLeft = 0,
        kFrontRight = 1,
        kRearLeft = 2,
        kRearRight = 3,
        kWheelCount = 4,
    };

    struct MecanumGeometry
    {
        // Mecanum wheel radius in metres.
        float wheel_radius_m{0.076f};
        // Distance from chassis centre to the front axle, in metres (lx).
        float half_wheelbase_m{0.200f};
        // Distance from chassis centre to the left wheel line, in metres (ly).
        float half_track_m{0.200f};
        // Export ceiling for a single wheel, rad/s. Commands above it are scaled
        // down proportionally for all four wheels so the direction is preserved.
        float max_wheel_rad_s{40.0f};
        // Per-wheel +1/-1. A wheel mounted mirrored (or wired with two phases
        // swapped) gets -1 so that a positive solved value still moves the
        // chassis forward.
        std::array<float, kWheelCount> wheel_sign{+1.0f, +1.0f, +1.0f, +1.0f};
    };

    struct ChassisTwist
    {
        float vx_m_s{0.0f};   // forward, +X
        float vy_m_s{0.0f};   // left, +Y
        float vw_rad_s{0.0f}; // counter-clockwise about +Z
    };

    class MecanumSolver
    {
    public:
        explicit MecanumSolver(const MecanumGeometry& geometry = MecanumGeometry{});

        // Inverse: body twist -> per-wheel output-shaft rad/s.
        // A single wheel that would exceed max_wheel_rad_s scales the whole set,
        // so a combined command keeps its direction instead of skewing.
        [[nodiscard]] std::array<float, kWheelCount> solve(const ChassisTwist& cmd) const;

        // Forward: per-wheel rad/s -> body twist. Used for odometry and to check
        // that solve() and forward() agree.
        [[nodiscard]] ChassisTwist forward(const std::array<float, kWheelCount>& wheel_rad_s) const;

        [[nodiscard]] const MecanumGeometry& geometry() const { return m_geometry; }

        // Rejects (and ignores) non-finite or non-positive dimensions/limits.
        bool setGeometry(const MecanumGeometry& geometry);

        [[nodiscard]] bool valid() const { return m_valid; }

    private:
        MecanumGeometry m_geometry{};
        bool m_valid{false};
    };
}
