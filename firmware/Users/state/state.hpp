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
    // Commanded speed for the wheel currently driven by the shell, 0 otherwise.
    std::array<float, 4> target_speed_rad_s;
    std::array<float, 4> current_a;
    // Output-shaft angle in radians, relative to the last resetZero() call.
    std::array<float, 4> position_rad;
    std::array<uint8_t, 4> temperature_c;
    std::array<uint8_t, 4> error_code;
    uint8_t online_mask;
    uint32_t timestamp_ms; // Publication time, not the last feedback time.

    // SC0 验收用观测值：rx_count 是累计反馈帧数，feedback_hz 是任务侧 1 s 窗口
    // 统计算出的实测反馈频率（正常应等于电调设置的反馈频率）；
    // dt_ms / loop_hz 是 DWT 实测的控制周期（正常应等于 chassis_def::kPeriodMs）。
    std::array<uint32_t, 4> rx_count;
    std::array<uint16_t, 4> feedback_hz;
    float dt_ms;
    uint16_t loop_hz;

    // Fault monitoring (C6). fault_flags is a bit mask of what is wrong right
    // now, fault_wheels marks which ESC IDs are involved, and fault_active says
    // the task is in FAULT_SAFE (all four wheels forced to zero output).
    uint8_t fault_flags;
    uint8_t fault_wheels;
    bool fault_active;
    // Milliseconds the wheels have been continuously healthy; 0 while faulty.
    uint32_t fault_healthy_ms;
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

// Board LED target. The shell only publishes the requested colour here; the led
// task owns SPI6 and is the single writer of the WS2812 hardware.
struct LedState
{
    bool manual;   // true = hold rgb, false = automatic blinking pattern
    uint8_t r;
    uint8_t g;
    uint8_t b;
};
static_assert(std::is_trivially_copyable_v<LedState>);

// Effective motor control configuration, published every cycle by the chassis
// task. The command *requests* travel through chassis_cmd (they need hold,
// expiry and latch semantics that a snapshot cannot express); this struct is the
// read-only mirror the shell and any other observer look at.
struct ChassisCommandState
{
    uint8_t mode;      // 0 idle, 1 current, 2 speed, 4 twist
    uint8_t wheel;     // 0..3, the wheel currently driven (meaningful when mode != 0)
    uint8_t loop_mode; // 0 speed only, 2 speed->current
    bool estop;        // emergency stop latched
    float target;      // command value in the units implied by mode
    std::array<float, 4> speed_kp;
    std::array<float, 4> speed_ki;
    std::array<float, 4> speed_kd;
    std::array<float, 4> speed_integral_limit;
    std::array<float, 4> speed_max_output;
    uint32_t timestamp_ms;

    // Yaw 航向补偿（C4）：任务每周期回写，Shell 的 "yaw" 命令靠这些值做对比。
    bool yaw_enabled;     // 补偿是否开启
    bool yaw_holding;     // 当前是否处于航向保持（未主动自转）
    float yaw_target;     // 锁定的目标航向 (rad, -pi..pi)
    float yaw_current;    // 当前航向 (rad)
    float yaw_error;      // wrap_to_pi(target - current) (rad)
    float yaw_comp;       // 本周期叠加的补偿角速度 (rad/s)

    // 小陀螺（C5）：本周期实际下发的自转角速度，以及按轮速预算算出的上限。
    // 平移打杆时 spin_cap 会低于 kSpinRateRadS，说明自转正在给平移让路。
    float spin_omega;
    float spin_cap;
};
static_assert(std::is_trivially_copyable_v<ChassisCommandState>);

#endif //ZENITH_STATE_HPP
