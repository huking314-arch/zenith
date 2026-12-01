#ifndef ZENITH_STATE_HPP
#define ZENITH_STATE_HPP

#include "SeqBuf.hpp"
#include <array>
#include <cstdint>
#include <type_traits>
#include <utility>

namespace state
{
    namespace detail
    {
        template <typename T>
        SeqBuf<T>& buf()
        {
            static SeqBuf<T> s;
            return s;
        }
    }

    template <typename T>
    T get()
    {
        return detail::buf<T>().read();
    }

    template <typename T>
    void write(const T& val)
    {
        detail::buf<T>().write(val);
    }

    template <typename T, typename Func>
    void manipulate(Func&& func)
    {
        detail::buf<T>().manipulate(std::forward<Func>(func));
    }
}

struct ImuState
{
    /** 3D vector helper used for gyro/accel values. */
    struct Vector3
    {
        float x, y, z; /**< X/Y/Z components in SI units (m/s^2 or rad/s). */
    };

    /** Basic quaternion representation for orientation. */
    struct Quaternion
    {
        float w, x, y, z; /**< Unit quaternion components (w is scalar part). */
    } quat;

    struct EulerAngle
    {
        float pitch, roll, yaw;
    } euler_angle;

    Vector3 gyro; /**< Gyroscope readings (rad/s). */
    Vector3 accel; /**< Accelerometer readings (m/s^2). */
};

// Wheel index 0..3 corresponds to C620 ESC ID 1..4.
struct ChassisState
{
    std::array<float, 4> speed_rad_s;
    std::array<float, 4> current_a;
    std::array<uint8_t, 4> error_code;
    uint8_t online_mask;
    uint32_t timestamp_ms; // Publication time, not the last feedback time.
};

// The skeleton populates joint 0 only; check the online bit before using a joint.
struct ArmState
{
    std::array<float, 6> position_rad;
    std::array<float, 6> speed_rad_s;
    std::array<uint16_t, 6> status;
    uint8_t online_mask;
    uint32_t timestamp_ms;
};

struct RemoteState
{
    float lx, ly, rx, ry, wheel; // Normalized to [-1, 1] after deadband.
    uint8_t switch_state; // 0, 1 or 2.
    uint8_t pause_btn, custom_left, custom_right, trigger;
    int16_t mouse_x, mouse_y, mouse_z;
    uint8_t mouse_left, mouse_right, mouse_middle;
    uint16_t key_mask;
    bool online;
    uint32_t last_rx_ms;
    uint32_t rx_count;
};
static_assert(std::is_trivially_copyable_v<RemoteState>);

struct CustomControllerState
{
    std::array<uint8_t, 30> payload; // Raw 0x0302 data; the arm task decodes joint targets.
    bool online;
    uint32_t last_rx_ms;
    uint32_t rx_count;
};
static_assert(std::is_trivially_copyable_v<CustomControllerState>);

#endif //ZENITH_STATE_HPP
