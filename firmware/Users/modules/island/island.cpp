#include "island.hpp"

#include "island_motor_def.hpp"

#include "dji_m3508.hpp"
#include "logging.h"

#include <cmath>

namespace island
{
    namespace
    {
        using island_def::kCanBus;
        using island_def::kEscIdLeftLeg;
        using island_def::kEscIdLeftTrack;
        using island_def::kEscIdRightLeg;
        using island_def::kEscIdRightTrack;

        constexpr std::size_t kCount = 4;

        // 四个电机实例。槽位顺序即 0x1FF 帧内的顺序。
        //
        // 必须**惰性构造**（函数内静态）：文件作用域静态会在 main() 之前构造，
        // 那时 CubeMX 还没跑，hfdcan2.Instance 仍是 nullptr，busIndex() 认不出总线，
        // MotorBase 构造函数会静默返回——RMS 注册丢失、0x205..0x208 也不进硬件滤波。
        struct Motors
        {
            motor::DjiM3508Motor right_track;
            motor::DjiM3508Motor left_track;
            motor::DjiM3508Motor left_leg;
            motor::DjiM3508Motor right_leg;
        };

        Motors& motors()
        {
            // 构造函数是 explicit，成员必须显式构造
            static Motors m{
                motor::DjiM3508Motor{kCanBus, {.esc_id = kEscIdRightTrack}},
                motor::DjiM3508Motor{kCanBus, {.esc_id = kEscIdLeftTrack}},
                motor::DjiM3508Motor{kCanBus, {.esc_id = kEscIdLeftLeg}},
                motor::DjiM3508Motor{kCanBus, {.esc_id = kEscIdRightLeg}},
            };
            return m;
        }

        motor::DjiM3508Motor& wheelOf(Index which)
        {
            auto& m = motors();
            switch (which)
            {
            case Index::rightTrack:
                return m.right_track;
            case Index::leftTrack:
                return m.left_track;
            case Index::leftLeg:
                return m.left_leg;
            case Index::rightLeg:
            default:
                return m.right_leg;
            }
        }

        bool g_initialised = false;

        // ---- 履带 ----
        float g_track_cmd[kCount]{};

        // ---- 腿关节 ----
        struct LegState
        {
            float target_rad = island_def::kLegRetractedRad;
            std::uint32_t start_ms = 0;
            bool moving = false;
        };
        LegState g_leg[2]; // 0 = leftLeg, 1 = rightLeg

        LegState& legStateOf(Index which)
        {
            return (which == Index::leftLeg) ? g_leg[0] : g_leg[1];
        }

        /// 速度死区：低于起转门槛的小目标直接归零，避免堵转积分发热。
        float applySpeedDeadband(float target)
        {
            constexpr float kDead = island_def::kSpeedTargetDeadband;
            return (target > -kDead && target < kDead) ? 0.0f : target;
        }

        /// 腿关节位置环：P 控制 + 限速 + 最小爬行速度（防低速卡死）。
        /// 返回本周期应下发的速度目标；到位或超时返回 0 并清 moving。
        float stepLeg(Index which, float pos_rad, std::uint32_t now_ms)
        {
            LegState& st = legStateOf(which);
            if (!st.moving)
                return 0.0f;

            const float err = st.target_rad - pos_rad;
            const float abs_err = (err < 0.0f) ? -err : err;

            if (abs_err < island_def::kLegPosDeadbandRad)
            {
                st.moving = false;
                log_inf("[island] %s leg reached %.3f rad",
                        (which == Index::leftLeg) ? "left" : "right",
                        static_cast<double>(pos_rad));
                return 0.0f;
            }

            if (static_cast<std::uint32_t>(now_ms - st.start_ms) > island_def::kLegPosTimeoutMs)
            {
                st.moving = false;
                log_wrn("[island] %s leg timeout at %.3f rad (err %.3f)",
                        (which == Index::leftLeg) ? "left" : "right",
                        static_cast<double>(pos_rad), static_cast<double>(err));
                return 0.0f;
            }

            float vel = err * island_def::kLegPosKp;
            if (vel > island_def::kLegMaxRadS)
                vel = island_def::kLegMaxRadS;
            if (vel < -island_def::kLegMaxRadS)
                vel = -island_def::kLegMaxRadS;

            // 最小爬行速度：M3508 + 19:1 低于约 0.6~0.8 rad/s 起转不了
            if (vel >= 0.0f && vel < island_def::kLegCreepRadS)
                vel = island_def::kLegCreepRadS;
            else if (vel < 0.0f && vel > -island_def::kLegCreepRadS)
                vel = -island_def::kLegCreepRadS;

            return vel;
        }
    }

    bool init()
    {
        // 先构造电机（注册 RX 0x205..0x208），必须在 MotorBase::initBus(&hfdcan2) 之前
        // 调用：硬件滤波器范围在那时固化，晚注册的 ID 会被静默丢弃。
        // 总线本身由底盘任务统一 initBus（CAN2 上有三个设备，只允许一个初始化者）。
        (void)motors();
        for (std::size_t i = 0; i < kCount; ++i)
            wheelOf(static_cast<Index>(i)).disable();

        g_leg[0].target_rad = island_def::kLegRetractedRad;
        g_leg[1].target_rad = island_def::kLegRetractedRad;
        g_initialised = true;
        log_inf("[island] ready: 4 motors on FDCAN2 group 0x%03lx (IDs %u/%u/%u/%u)",
                static_cast<unsigned long>(island_def::kTxGroupId),
                static_cast<unsigned>(kEscIdRightTrack), static_cast<unsigned>(kEscIdLeftTrack),
                static_cast<unsigned>(kEscIdLeftLeg), static_cast<unsigned>(kEscIdRightLeg));
        return true;
    }

    void poll(float dt_s)
    {
        if (!g_initialised)
            return;

        // 没有任何登岛电机在线时，不驱动也不组帧。
        // 否则会往一条没有应答的总线上发 0x1FF，让 CAN2（与底盘共线）反复 bus-off。
        if (onlineMask() == 0)
            return;

        const std::uint32_t now_ms = HAL_GetTick();

        for (std::size_t i = 0; i < kCount; ++i)
        {
            const auto which = static_cast<Index>(i);
            auto& wheel = wheelOf(which);

            float target = 0.0f;

            if (which == Index::rightTrack || which == Index::leftTrack)
            {
                target = g_track_cmd[i];
            }
            else
            {
                target = stepLeg(which, wheel.feedback().position_rad, now_ms);
            }

            target = applySpeedDeadband(target);

            if (target == 0.0f)
            {
                wheel.disable();
            }
            else
            {
                wheel.enable();
                wheel.setSpeedRadPerSec(target);
                wheel.updateControl(dt_s);
            }
        }

        // 只发自己那一组（0x1FF），0x200 由底盘独占，避免重复发送
        static std::uint32_t s_flush_div = 0;
        if (++s_flush_div < island_def::kFlushDiv)
            return;
        s_flush_div = 0;
        motor::DjiM3508Motor::flushGroup(kCanBus, island_def::kTxGroupId);
    }

    //  履带
    void setTrackSpeed(Index which, float rad_s)
    {
        if (which != Index::rightTrack && which != Index::leftTrack)
            return;
        if (rad_s > island_def::kTrackMaxRadS)
            rad_s = island_def::kTrackMaxRadS;
        if (rad_s < -island_def::kTrackMaxRadS)
            rad_s = -island_def::kTrackMaxRadS;
        g_track_cmd[static_cast<std::size_t>(which)] = rad_s;
    }

    void stopTracks()
    {
        g_track_cmd[0] = 0.0f;
        g_track_cmd[1] = 0.0f;
    }

    float trackSpeed(Index which)
    {
        if (which != Index::rightTrack && which != Index::leftTrack)
            return 0.0f;
        return g_track_cmd[static_cast<std::size_t>(which)];
    }

    //  腿关节
    void setLegTarget(Index which, float rad)
    {
        if (which != Index::leftLeg && which != Index::rightLeg)
            return;

        if (island_def::kLegSoftLimitEnable)
        {
            const float lo = island_def::kLegRetractedRad;
            const float hi = island_def::kLegExtendedRad;
            const float min_v = (lo < hi) ? lo : hi;
            const float max_v = (lo < hi) ? hi : lo;
            if (rad < min_v)
                rad = min_v;
            if (rad > max_v)
                rad = max_v;
        }

        LegState& st = legStateOf(which);
        st.target_rad = rad;
        st.start_ms = HAL_GetTick();
        st.moving = true;
    }

    void extendLegs()
    {
        setLegTarget(Index::leftLeg, island_def::kLegExtendedRad);
        setLegTarget(Index::rightLeg, island_def::kLegExtendedRad);
    }

    void retractLegs()
    {
        setLegTarget(Index::leftLeg, island_def::kLegRetractedRad);
        setLegTarget(Index::rightLeg, island_def::kLegRetractedRad);
    }

    void stopLegs()
    {
        g_leg[0].moving = false;
        g_leg[1].moving = false;
    }

    float legTarget(Index which)
    {
        if (which != Index::leftLeg && which != Index::rightLeg)
            return 0.0f;
        return legStateOf(which).target_rad;
    }

    float legPosition(Index which)
    {
        return wheelOf(which).feedback().position_rad;
    }

    // 整体
    void stopAll()
    {
        stopTracks();
        stopLegs();
        for (std::size_t i = 0; i < kCount; ++i)
            wheelOf(static_cast<Index>(i)).disable();
    }

    bool active()
    {
        if ((g_track_cmd[0] > island_def::kIslandActiveTrackRadS) ||
            (g_track_cmd[0] < -island_def::kIslandActiveTrackRadS) ||
            (g_track_cmd[1] > island_def::kIslandActiveTrackRadS) ||
            (g_track_cmd[1] < -island_def::kIslandActiveTrackRadS))
            return true;

        if (g_leg[0].moving || g_leg[1].moving)
            return true;

        return false;
    }

    std::uint8_t onlineMask()
    {
        std::uint8_t mask = 0;
        for (std::size_t i = 0; i < kCount; ++i)
        {
            if (wheelOf(static_cast<Index>(i)).isOnline(island_def::kOfflineTimeoutMs))
                mask |= static_cast<std::uint8_t>(1u << i);
        }
        return mask;
    }

    void printStatus()
    {
        static const char* kNames[kCount] = {"RTrack", "LTrack", "LLeg", "RLeg"};
        const std::uint8_t mask = onlineMask();
        log_inf("[island] online=0x%X active=%d", static_cast<unsigned>(mask), active() ? 1 : 0);

        for (std::size_t i = 0; i < kCount; ++i)
        {
            auto& w = wheelOf(static_cast<Index>(i));
            const auto fb = w.feedback();
            const auto ext = w.extendedFeedback();
            const float cmd = g_track_cmd[i];
            log_inf("  %s id=%u pos=%+.3f rad  spd=%+.2f  cmd=%+.2f  cur=%+.2f A  T=%uC  err=%u",
                    kNames[i], static_cast<unsigned>(i + 1), static_cast<double>(fb.position_rad),
                    static_cast<double>(fb.speed_rad_s), static_cast<double>(cmd),
                    static_cast<double>(fb.current_a), static_cast<unsigned>(ext.temperature_c),
                    static_cast<unsigned>(ext.error));
        }
    }
}
