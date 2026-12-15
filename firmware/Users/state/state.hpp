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

    // 验收观测：累计反馈帧数、1 s 窗口实测反馈频率、DWT 实测控制周期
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
    // SC6 战术状态（zenith::tactical::State 的数值），带优先级与滞回
    uint8_t tactical_state;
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

// 超电 Plus（FDCAN2，控制帧 0x001 / 反馈帧 0x100）。
// 字段对应手册 0x100 表：[0]可用 [1]状态 [2]能量% [3]电机功率÷2 [4]电压×10 [5]Chassis功率
// online 只看 CAN 是否在 200 ms 内回帧；available 是超电自报的"可用"。
struct SuperCapState
{
    bool online;
    bool available;
    bool energy_hold;         // 低电量锁定（≤5% 锁，<10% 保持），供排障观测
    uint8_t status_code;
    uint8_t energy_pct;
    uint16_t motor_power_w;   // 已 <<1 还原（0..500 W）
    float vbat_v;             // 已 /10 还原（V）
    uint8_t chassis_power_w;  // 超电自报的底盘功率（0..255 W）
    uint32_t last_rx_ms;
    uint32_t rx_count;
    uint32_t tx_count;
    uint32_t max_gap_ms;      // 相邻两帧 0x100 的最大间隔（正常约 5 ms）
    uint32_t loss_count;      // 间隔 > 200 ms 的次数（通信抖动计数）
    uint8_t tx_enable;
    uint8_t tx_power_limit_w;
    std::array<uint8_t, 8> raw;  // 最近一帧原始字节，排障时对照手册
};
static_assert(std::is_trivially_copyable_v<SuperCapState>);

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

    // 小陀螺：实际自转角速度与轮速预算上限（打杆时 omega 会被 cap 压低）
    float spin_omega;
    float spin_cap;
};
static_assert(std::is_trivially_copyable_v<ChassisCommandState>);

// 功率限制器每周期发布的观测量（SC4）。
// DATA[2] 恒为裁判功率上限（SuperCapState::tx_power_limit_w）；
// P_target 随档位/缓冲能量变化，是限制器的输入，两者是不同的量。
struct PowerLimitState
{
    float p_target_w;           // 本周期功率限制器目标（W）
    float p_pred_initial_w;     // 限制前四轮预测总功率（W）
    float p_pred_limited_w;     // 限制后四轮预测总功率（W）
    float scale_factor;         // 本周期缩放系数（1.0 = 未限）
    bool  was_limited;          // 本周期是否触发了限幅
    std::array<float, 4> cmd_raw;     // 进入限制器前的原始电流（C620 raw）
    std::array<float, 4> limited_raw; // 限制器输出的电流（C620 raw）
    // SC4 自动模式观测量
    float p_ref_w;              // DATA[2]：裁判底盘功率上限（W）
    float boost_eff_w;          // 本周期实际生效的加速量（W，含能量门限）
    float energy_pct;           // 超电能量百分比（0~100）
    uint32_t timestamp_ms;
    // SC5 实测功率外环（默认 OFF，Kp=Ki=0 时 correction=0，P_eff=P_target）
    float p_eff_w;              // 外环输出功率目标，传给限制器（W）
    float p_meas_lpf_w;         // LPF 滤波后的裁判实测底盘功率（W）
    float outer_correction_w;   // PI 修正量（W，负值=降功率，正值=升功率）
    bool  outer_loop_on;        // 外环是否开启
};
static_assert(std::is_trivially_copyable_v<PowerLimitState>);

// 裁判系统（PM02 User 口 → USART1）。0x0201 RobotStatus / 0x0202 PowerHeatData。
// chassis_power_limit_w 是 DATA[2] 的权威来源；chassis_power_w 是裁判实测的
// Chassis 口功率，比我们的模型准，可用于闭环校正。
struct RefereeState
{
    bool online;                    // 1 s 内收到过 0x0201

    // 0x0201 RobotStatus
    uint8_t  robot_id;
    uint8_t  robot_level;
    uint16_t current_hp;
    uint16_t maximum_hp;
    uint16_t chassis_power_limit_w;
    uint8_t  chassis_output_on;     // Chassis 口是否 24 V 输出

    // 0x0202 PowerHeatData
    float    chassis_voltage_v;
    float    chassis_current_a;
    float    chassis_power_w;
    uint16_t buffer_energy_j;

    // 诊断
    uint32_t rx_bytes;
    uint32_t rx_bursts;
    uint32_t robot_status_frames;
    uint32_t power_heat_frames;
    uint32_t ring_overflow;
    uint32_t push_errors;
    uint32_t robot_status_age_ms;
    uint32_t power_heat_age_ms;
};
static_assert(std::is_trivially_copyable_v<RefereeState>);

#endif //ZENITH_STATE_HPP
