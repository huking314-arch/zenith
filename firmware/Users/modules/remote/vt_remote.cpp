#include "vt_remote.hpp"

#include "RPL/Deserializer.hpp"
#include "RPL/Parser.hpp"
#include "RPL/Packets/RoboMaster/CustomControllerData.hpp"
#include "RPL/Packets/RoboMaster/RemoteControl.hpp"
#include "RPL/Packets/VT03RemotePacket.hpp"
#include "logging.h"
#include "state.hpp"
#include "windshell.hpp"

#include <algorithm>
#include <cstring>
#include <string_view>

// ============================================================================
// 两套实现共存说明
//
// 【当前启用】RPL 路线（里程碑 C2 明确要求）：
//   RPL::Parser<VT03RemotePacket, CustomControllerData, RemoteControl>
//   解析、CRC 校验、位压缩反序列化全部交给 RPL。
//
//   帧类型怎么区分：RPL 的 ConnectionMonitor 回调只通知"收到一帧"，不带类型，
//   所以类型归属改用 Deserializer 的按类型写入计数 write_count<T>()——RPL 每把
//   一帧写进内存池，该类型的计数就 +1。在 push_data() 前后各读一次计数，
//   计数变了的类型就是这一批字节里真实解析出来的类型（cmd + 长度 + CRC 都对上
//   才会写进内存池）。因此：
//     * 载荷静止（摇杆回中、挡位不变）时依然每帧刷新在线计时，不会误判断线；
//     * 只有 0x0302/0x0304 在发的时候 VT03 不会被拉回在线，断控保护有效；
//     * 不需要 memcmp 比较载荷，也不需要"这一帧到底属于谁"的猜测和补丁。
//   代价：RPL/Deserializer.hpp 需要本仓库的本地补丁 write_count()，
//   升级 RPL 后要按该函数的注释重新合入。
//
// 【备用实现】文件末尾注释块里的手写 21 字节解析器。
//   实测数据（2026-12-04）：73 帧/秒、11,000 帧 badcrc=0、底盘任务连续 2.5 分钟
//   无异常；而 RPL 版本曾复现"底盘任务 TCB 被覆盖"的卡死（第 1074 次循环后消失）。
//   保留它有两个用途：
//     1) 如果 RPL 路线再次复现卡死，可以直接切回来对照；
//     2) 它记录了协议的真实字段偏移（与手册 VT03&VT13 v1.0 逐条对应）。
//   切换方式：注释掉本文件的 RPL 实现段，解除末尾注释块即可。
// ============================================================================

namespace remote
{
    namespace
    {
        using Vt03Packet = VT03RemotePacket;
        using CustomPacket = CustomControllerData;
        using RemoteControlPacket = RemoteControl;

        Config g_cfg{};
        alignas(32) windshell::DmaRingBuffer<512> g_rx_rb __attribute__((section(".RAM_D2")));

        RPL::Deserializer<Vt03Packet, CustomPacket, RemoteControlPacket> g_des{};

        // Parser 不再需要 ConnectionMonitor：类型归属由下面的按类型写入计数判定，
        // 计数只在"这一帧真的被写进内存池"时才变，天然排除其它类型和其它 cmd。
        RPL::Parser<Vt03Packet, CustomPacket, RemoteControlPacket> g_parser{g_des};

        // 每次 push_data 的批大小。RPL::Parser 内部环形缓冲是
        // bit_ceil(max_frame_size * 4) = 256 字节（最大帧 39 字节 = 0x0302），
        // 一次喂太多会被整批拒绝，所以分小块送进去。
        constexpr std::size_t kFeedChunk = 64;

        /// 三种包各自累计写入帧数的快照，用来判断"这一批字节里收到了哪种包"。
        struct FrameMarks
        {
            std::uint32_t vt03;
            std::uint32_t cc;
            std::uint32_t rc;
        };

        FrameMarks readMarks()
        {
            return {g_des.write_count<Vt03Packet>(),
                    g_des.write_count<CustomPacket>(),
                    g_des.write_count<RemoteControlPacket>()};
        }

        std::uint32_t g_bytes = 0;
        std::uint32_t g_push_errors = 0;
        std::uint32_t g_last_err_ms = 0;

        std::uint32_t g_vt03_frames = 0;
        std::uint32_t g_cc_frames = 0;
        std::uint32_t g_rc_frames = 0;

        std::uint32_t g_vt03_last_ms = 0;
        bool g_vt03_online = false;
        std::uint32_t g_cc_last_ms = 0;
        bool g_cc_online = false;

        std::uint32_t nowMs()
        {
            return HAL_GetTick();
        }

        void logRejectThrottled()
        {
            const std::uint32_t now = nowMs();
            if (now - g_last_err_ms < 1000u)
                return;
            g_last_err_ms = now;
            log_err("Remote: parser rejected a batch, dropped %u batches so far",
                    static_cast<unsigned>(g_push_errors));
        }

        /// 用最近一帧 VT03 的内容发布快照。调用方（dispatchParsedFrames）
        /// 已经刷新了 g_vt03_last_ms / g_vt03_online / g_vt03_frames，
        /// 这里只做字段映射。
        void publishRemote(const Vt03Packet& pkt)
        {
            RemoteState st{};
            // 协议通道顺序：0/1 = 右摇杆 水平/竖直，2/3 = 左摇杆 竖直/水平
            st.rx = normalizeStick(pkt.right_stick_x, g_cfg.stick_deadband);
            st.ry = normalizeStick(pkt.right_stick_y, g_cfg.stick_deadband);
            st.ly = normalizeStick(pkt.left_stick_y, g_cfg.stick_deadband);
            st.lx = normalizeStick(pkt.left_stick_x, g_cfg.stick_deadband);
            st.wheel = normalizeStick(pkt.wheel, g_cfg.stick_deadband);
            st.switch_state = static_cast<std::uint8_t>(pkt.switch_state); // C=0 N=1 S=2
            st.pause_btn = static_cast<std::uint8_t>(pkt.pause_btn);
            st.custom_left = static_cast<std::uint8_t>(pkt.custom_left);
            st.custom_right = static_cast<std::uint8_t>(pkt.custom_right);
            st.trigger = static_cast<std::uint8_t>(pkt.trigger);
            st.mouse_x = pkt.mouse_x;
            st.mouse_y = pkt.mouse_y;
            st.mouse_z = pkt.mouse_z;
            st.mouse_left = static_cast<std::uint8_t>(pkt.mouse_left);
            st.mouse_right = static_cast<std::uint8_t>(pkt.mouse_right);
            st.mouse_middle = static_cast<std::uint8_t>(pkt.mouse_middle);

            st.key_mask = static_cast<std::uint16_t>(
                (pkt.key_w << 0) | (pkt.key_s << 1) | (pkt.key_a << 2) | (pkt.key_d << 3) |
                (pkt.key_shift << 4) | (pkt.key_ctrl << 5) | (pkt.key_q << 6) | (pkt.key_e << 7) |
                (pkt.key_r << 8) | (pkt.key_f << 9) | (pkt.key_g << 10) | (pkt.key_z << 11) |
                (pkt.key_x << 12) | (pkt.key_c << 13) | (pkt.key_v << 14) | (pkt.key_b << 15));

            st.online = g_vt03_online;
            st.last_rx_ms = g_vt03_last_ms;
            st.rx_count = g_vt03_frames;
            state::write(st);
        }

        /// 同 publishRemote：在线计时与帧计数由调用方先刷新。
        void publishCustom(const CustomPacket& pkt)
        {
            CustomControllerState cs{};
            constexpr std::size_t n =
                sizeof(cs.payload) < sizeof(pkt.data) ? sizeof(cs.payload) : sizeof(pkt.data);
            std::memcpy(cs.payload.data(), pkt.data.data(), n);

            cs.online = g_cc_online;
            cs.last_rx_ms = g_cc_last_ms;
            cs.rx_count = g_cc_frames;
            state::write(cs);
        }

        void expireIfStale()
        {
            const std::uint32_t now = nowMs();

            if (g_vt03_online && static_cast<std::uint32_t>(now - g_vt03_last_ms) > g_cfg.timeout_ms)
            {
                g_vt03_online = false;
                state::write(RemoteState{}); // 全零 + offline
                log_wrn("Remote: VT03/VT13 link lost (%u ms without a valid frame)",
                        static_cast<unsigned>(now - g_vt03_last_ms));
            }

            if (g_cc_online && static_cast<std::uint32_t>(now - g_cc_last_ms) > g_cfg.timeout_ms)
            {
                g_cc_online = false;
                state::write(CustomControllerState{});
                log_wrn("Remote: custom controller link lost (%u ms without a valid frame)",
                        static_cast<unsigned>(now - g_cc_last_ms));
            }
        }

        /// 把 DMA 环形缓冲的新字节直接喂给解析器，不再额外拷贝批次缓冲。
        struct RingSink
        {
            void feed(std::string_view chunk) const
            {
                feedBytes({reinterpret_cast<const std::uint8_t*>(chunk.data()), chunk.size()});
            }
        };

        /// 一批字节喂完之后，用按类型的写入计数判断这一批里解析出了哪几种包。
        /// 计数变了就说明 RPL 真的解出了这种包（帧头 + 长度 + CRC 全部对上，
        /// 并且被写进了该类型的内存池），于是刷新它的在线计时：
        ///   * 载荷静止（摇杆回中、挡位不变）时同样每帧刷新，不会误判断线；
        ///   * 0x0302/0x0304 的写入计数只影响 CC，VT03 缺席时不会被拉回在线，
        ///     断控保护不受影响。
        void dispatchParsedFrames(const FrameMarks& before, const FrameMarks& after)
        {
            const std::uint32_t now = nowMs();

            if (after.vt03 != before.vt03)
            {
                g_vt03_frames += after.vt03 - before.vt03;
                g_vt03_last_ms = now;
                g_vt03_online = true;
                publishRemote(g_des.get<Vt03Packet>());
            }

            if (after.cc != before.cc)
            {
                g_cc_frames += after.cc - before.cc;
                g_cc_last_ms = now;
                g_cc_online = true;
                publishCustom(g_des.get<CustomPacket>());
            }

            // 0x0304 只做统计：目前没有模块消费键鼠遥控帧。
            g_rc_frames += after.rc - before.rc;
        }
    }

    bool init(const Config& cfg)
    {
        if (!cfg.uart || !cfg.uart->hdmarx)
            return false;

        g_cfg = cfg;
        g_rx_rb.reset();
        g_bytes = 0;
        g_push_errors = 0;
        g_last_err_ms = 0;
        g_vt03_frames = 0;
        g_cc_frames = 0;
        g_rc_frames = 0;
        g_vt03_last_ms = 0;
        g_vt03_online = false;
        g_cc_last_ms = 0;
        g_cc_online = false;

        state::write(RemoteState{});
        state::write(CustomControllerState{});

        const auto status = HAL_UART_Receive_DMA(cfg.uart, g_rx_rb.data(), g_rx_rb.size());
        if (status != HAL_OK)
        {
            log_err("Remote: RX DMA start failed (%d)", static_cast<int>(status));
            return false;
        }
        return true;
    }

    void poll()
    {
        if (!g_cfg.uart || !g_cfg.uart->hdmarx)
            return;

        static const RingSink sink{};
        const auto result = g_rx_rb.sync_and_feed(sink, __HAL_DMA_GET_COUNTER(g_cfg.uart->hdmarx));
        if (result.status == windshell::DmaSyncStatus::invalid_ndtr)
        {
            const std::uint32_t now = nowMs();
            if (now - g_last_err_ms >= 1000u)
            {
                g_last_err_ms = now;
                log_err("Remote: invalid UART RX DMA count");
            }
        }
        expireIfStale();
    }

    void feedBytes(std::span<const std::uint8_t> bytes)
    {
        g_bytes += static_cast<std::uint32_t>(bytes.size());

        std::size_t offset = 0;
        while (offset < bytes.size())
        {
            const std::size_t chunk = std::min(kFeedChunk, bytes.size() - offset);
            const FrameMarks before = readMarks();

            if (!g_parser.push_data(bytes.data() + offset, chunk))
            {
                ++g_push_errors;
                logRejectThrottled();
            }
            offset += chunk;

            dispatchParsedFrames(before, readMarks());
        }
    }

    float normalizeStick(uint16_t raw, float deadband)
    {
        constexpr float kCenter = 1024.0f;
        constexpr float kHalfSpan = 660.0f; // 1024 - 364 = 1684 - 1024

        float v = (static_cast<float>(raw) - kCenter) / kHalfSpan;
        if (v > 1.0f)
            v = 1.0f;
        if (v < -1.0f)
            v = -1.0f;
        if (deadband > 0.0f && v < deadband && v > -deadband)
            v = 0.0f;
        return v;
    }

    Stats stats()
    {
        Stats s{};
        s.bytes = g_bytes;
        s.total_frames = g_vt03_frames + g_cc_frames + g_rc_frames;
        s.vt03_frames = g_vt03_frames;
        s.cc_frames = g_cc_frames;
        s.rc_frames = g_rc_frames;
        s.push_errors = g_push_errors;
        s.last_rx_ms = g_vt03_last_ms;
        s.online = g_vt03_online;
        s.cc_online = g_cc_online;
        s.age_ms = g_vt03_online ? static_cast<std::uint32_t>(nowMs() - g_vt03_last_ms) : 0u;
        return s;
    }
}
