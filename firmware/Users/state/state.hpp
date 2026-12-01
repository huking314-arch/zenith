#ifndef INC_4PI_STATE_HPP
#define INC_4PI_STATE_HPP

#include "SeqBuf.hpp"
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

#endif //INC_4PI_STATE_HPP
