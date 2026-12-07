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
//   帧计数用 RPL 官方的 ConnectionMonitor 拿"总帧数"，再按载荷变化归到具体类型。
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

        /// RPL 连接监视器：每成功解析一帧（CRC 已通过）回调一次。
        /// Parser 只提供这个不带类型信息的钩子，所以类型归属在下面按载荷变化判断。
        std::uint32_t g_total_frames = 0;
        std::uint32_t g_max_total_frames = 0; // 便于发现计数回绕/异常
        struct FrameMonitor
        {
            void on_packet_received() noexcept
            {
                ++g_total_frames;
                if (g_total_frames > g_max_total_frames)
                    g_max_total_frames = g_total_frames;
            }
        };

        RPL::Parser<FrameMonitor, Vt03Packet, CustomPacket, RemoteControlPacket> g_parser{g_des};

        // 每次 push_data 的批大小。RPL::Parser 内部环形缓冲是
        // bit_ceil(max_frame_size * 4) = 256 字节（最大帧 39 字节 = 0x0302），
        // 一次喂太多会被整批拒绝，所以分小块送进去。
        constexpr std::size_t kFeedChunk = 64;

        std::uint32_t g_bytes = 0;
        std::uint32_t g_push_errors = 0;
        std::uint32_t g_last_err_ms = 0;

        std::uint32_t g_vt03_frames = 0;
        std::uint32_t g_cc_frames = 0;
        std::uint32_t g_rc_frames = 0;
        std::uint32_t g_dup_frames = 0; // 载荷与上一帧完全相同的帧

        std::uint32_t g_vt03_last_ms = 0;
        bool g_vt03_online = false;
        std::uint32_t g_cc_last_ms = 0;
        bool g_cc_online = false;
        std::uint32_t g_rc_last_ms = 0;

        Vt03Packet g_last_vt03{};
        CustomPacket g_last_cc{};
        RemoteControlPacket g_last_rc{};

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

            g_vt03_last_ms = nowMs();
            g_vt03_online = true;
            st.online = true;
            st.last_rx_ms = g_vt03_last_ms;
            st.rx_count = ++g_vt03_frames;
            state::write(st);
        }

        void publishCustom(const CustomPacket& pkt)
        {
            CustomControllerState cs{};
            constexpr std::size_t n =
                sizeof(cs.payload) < sizeof(pkt.data) ? sizeof(cs.payload) : sizeof(pkt.data);
            std::memcpy(cs.payload.data(), pkt.data.data(), n);

            g_cc_last_ms = nowMs();
            g_cc_online = true;
            cs.online = true;
            cs.last_rx_ms = g_cc_last_ms;
            cs.rx_count = ++g_cc_frames;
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

        /// 一帧解析成功后判断它属于哪个类型：载荷变了的就是它。
        /// 三种载荷都没变说明是重复帧（例如摇杆静止时的 VT03），按 VT03 计时，
        /// 否则静止状态会被误判成断线。
        void dispatchParsedFrames()
        {
            const Vt03Packet vt = g_des.get<Vt03Packet>();
            const CustomPacket cc = g_des.get<CustomPacket>();
            const RemoteControlPacket rc = g_des.get<RemoteControlPacket>();

            bool changed = false;

            if (std::memcmp(&vt, &g_last_vt03, sizeof(vt)) != 0)
            {
                g_last_vt03 = vt;
                publishRemote(vt);
                changed = true;
            }
            if (std::memcmp(&cc, &g_last_cc, sizeof(cc)) != 0)
            {
                g_last_cc = cc;
                publishCustom(cc);
                changed = true;
            }
            if (std::memcmp(&rc, &g_last_rc, sizeof(rc)) != 0)
            {
                g_last_rc = rc;
                g_rc_last_ms = nowMs();
                ++g_rc_frames;
                changed = true;
            }

            if (!changed)
            {
                // 重复帧（摇杆静止时的 VT03 就是这种情况）只刷新时间戳，
                // 否则静止状态会被误判成断线。若之前已经超时清零，则重新发布一次
                // 当前值，保证 online 与状态一致。
                ++g_dup_frames;
                const bool was_offline = !g_vt03_online;
                g_vt03_last_ms = nowMs();
                g_vt03_online = true;
                if (was_offline)
                    publishRemote(g_last_vt03);
            }
        }
    }

    bool init(const Config& cfg)
    {
        if (!cfg.uart || !cfg.uart->hdmarx)
            return false;

        g_cfg = cfg;
        g_rx_rb.reset();
        g_total_frames = 0;
        g_max_total_frames = 0;
        g_bytes = 0;
        g_push_errors = 0;
        g_last_err_ms = 0;
        g_vt03_frames = 0;
        g_cc_frames = 0;
        g_rc_frames = 0;
        g_dup_frames = 0;
        g_vt03_last_ms = 0;
        g_vt03_online = false;
        g_cc_last_ms = 0;
        g_cc_online = false;
        g_rc_last_ms = 0;
        g_last_vt03 = Vt03Packet{};
        g_last_cc = CustomPacket{};
        g_last_rc = RemoteControlPacket{};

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
            const std::uint32_t before = g_total_frames;

            if (!g_parser.push_data(bytes.data() + offset, chunk))
            {
                ++g_push_errors;
                logRejectThrottled();
            }
            offset += chunk;

            if (g_total_frames != before)
                dispatchParsedFrames();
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
        s.total_frames = g_max_total_frames;
        s.vt03_frames = g_vt03_frames;
        s.cc_frames = g_cc_frames;
        s.rc_frames = g_rc_frames;
        s.dup_frames = g_dup_frames;
        s.push_errors = g_push_errors;
        s.last_rx_ms = g_vt03_last_ms;
        s.online = g_vt03_online;
        s.cc_online = g_cc_online;
        s.age_ms = g_vt03_online ? static_cast<std::uint32_t>(nowMs() - g_vt03_last_ms) : 0u;
        return s;
    }
}

// ============================================================================
// 备用实现：手写 21 字节解析器（当前未启用，保留作对照）
//
// 实测：73 帧/秒、11,000 帧 badcrc=0、底盘任务连续 2.5 分钟无异常。
// 协议：Manual《RoboMaster 裁判系统相机图传模块 VT03&VT13 使用说明书 v1.0》
//       921600 8N1，每 14 ms 一帧 21 字节 = A9 53 + 17 字节位压缩载荷 + CRC16。
//       CRC 实测为 MCRF4XX（反射版），与手册写的 CCITT-FALSE 不符；
//       手写版两种都试，并把命中的组合记录下来。
// ============================================================================
#if 0
namespace remote_handwritten_reference
{
    namespace
    {
        constexpr std::size_t kFrameLen = 21;
        constexpr std::size_t kCrcOffset = 19;
        constexpr std::uint8_t kHead0 = 0xA9;
        constexpr std::uint8_t kHead1 = 0x53;
        constexpr float kStickCenter = 1024.0f;
        constexpr float kStickHalfSpan = 660.0f;

        // 帧累加器。唯一写入点是 appendByte()，写之前检查 < kFrameLen，
        // 所以不论收到什么数据都不可能越界写。
        std::uint8_t g_acc[kFrameLen]{};
        std::size_t g_acc_len = 0;

        std::uint32_t g_frames = 0;
        std::uint32_t g_bad_crc = 0;
        std::uint32_t g_resync = 0;
        std::uint8_t g_crc_variant = 0;

        // CRC-16/CCITT-FALSE：poly 0x1021，init 0xFFFF，不反射，无 XOR。
        std::uint16_t crcCcittFalse(const std::uint8_t* p, std::size_t n)
        {
            std::uint16_t crc = 0xFFFFu;
            for (std::size_t i = 0; i < n; ++i)
            {
                crc ^= static_cast<std::uint16_t>(p[i]) << 8;
                for (int b = 0; b < 8; ++b)
                    crc = (crc & 0x8000u) ? static_cast<std::uint16_t>((crc << 1) ^ 0x1021u)
                                          : static_cast<std::uint16_t>(crc << 1);
            }
            return crc;
        }

        // CRC-16/MCRF4XX：poly 0x1021，init 0xFFFF，输入输出都反射（实测设备用这个）。
        std::uint16_t crcMcrf4xx(const std::uint8_t* p, std::size_t n)
        {
            std::uint16_t crc = 0xFFFFu;
            for (std::size_t i = 0; i < n; ++i)
            {
                crc ^= p[i];
                for (int b = 0; b < 8; ++b)
                    crc = (crc & 1u) ? static_cast<std::uint16_t>((crc >> 1) ^ 0x8408u)
                                     : static_cast<std::uint16_t>(crc >> 1);
            }
            return crc;
        }

        // 两种 CRC × 两种字节序都试，命中即接受，并记录命中的组合。
        // 变体编号：1=CCITT/LE 2=CCITT/BE 3=MCRF4XX/LE 4=MCRF4XX/BE
        bool verifyCrc(const std::uint8_t* f, std::uint8_t& variant)
        {
            const auto raw = static_cast<std::uint16_t>(f[kCrcOffset] | (f[kCrcOffset + 1] << 8));
            const auto swapped = static_cast<std::uint16_t>((raw >> 8) | (raw << 8));
            const std::uint16_t ccitt = crcCcittFalse(f, kCrcOffset);
            const std::uint16_t mcrf = crcMcrf4xx(f, kCrcOffset);

            if (ccitt == raw) { variant = 1; return true; }
            if (ccitt == swapped) { variant = 2; return true; }
            if (mcrf == raw) { variant = 3; return true; }
            if (mcrf == swapped) { variant = 4; return true; }
            variant = 0;
            return false;
        }

        /// 取 LSB-first 位段，len <= 16。
        std::uint32_t bitsAt(const std::uint8_t* f, unsigned off, unsigned len)
        {
            std::uint32_t v = 0;
            for (unsigned i = 0; i < len; ++i)
            {
                const unsigned bit = off + i;
                v |= static_cast<std::uint32_t>((f[bit >> 3] >> (bit & 7u)) & 1u) << i;
            }
            return v;
        }

        std::uint16_t bits16(const std::uint8_t* f, unsigned off)
        {
            return static_cast<std::uint16_t>(bitsAt(f, off, 16));
        }

        std::int16_t bitsS16(const std::uint8_t* f, unsigned off)
        {
            return static_cast<std::int16_t>(bits16(f, off));
        }

        void publishFrame(const std::uint8_t* f)
        {
            RemoteState st{};
            // 通道 0/1 = 右摇杆 水平/竖直，通道 2/3 = 左摇杆 竖直/水平
            st.rx = normalizeStick(static_cast<std::uint16_t>(bitsAt(f, 16, 11)), 0.03f);
            st.ry = normalizeStick(static_cast<std::uint16_t>(bitsAt(f, 27, 11)), 0.03f);
            st.ly = normalizeStick(static_cast<std::uint16_t>(bitsAt(f, 38, 11)), 0.03f);
            st.lx = normalizeStick(static_cast<std::uint16_t>(bitsAt(f, 49, 11)), 0.03f);
            st.wheel = normalizeStick(static_cast<std::uint16_t>(bitsAt(f, 65, 11)), 0.03f);
            st.switch_state = static_cast<std::uint8_t>(bitsAt(f, 60, 2)); // C=0 N=1 S=2
            st.pause_btn = static_cast<std::uint8_t>(bitsAt(f, 62, 1));
            st.custom_left = static_cast<std::uint8_t>(bitsAt(f, 63, 1));
            st.custom_right = static_cast<std::uint8_t>(bitsAt(f, 64, 1));
            st.trigger = static_cast<std::uint8_t>(bitsAt(f, 76, 1));
            st.mouse_x = bitsS16(f, 80);
            st.mouse_y = bitsS16(f, 96);
            st.mouse_z = bitsS16(f, 112);
            st.mouse_left = static_cast<std::uint8_t>(bitsAt(f, 128, 2));
            st.mouse_right = static_cast<std::uint8_t>(bitsAt(f, 130, 2));
            st.mouse_middle = static_cast<std::uint8_t>(bitsAt(f, 132, 2));
            st.key_mask = bits16(f, 136);

            st.online = true;
            st.last_rx_ms = HAL_GetTick();
            st.rx_count = ++g_frames;
            state::write(st);
        }

        void appendByte(std::uint8_t b)
        {
            if (g_acc_len == 0 && b != kHead0)
                return;

            if (g_acc_len == 1 && b != kHead1)
            {
                g_acc_len = (b == kHead0) ? 1u : 0u;
                ++g_resync;
                return;
            }

            if (g_acc_len < kFrameLen)
                g_acc[g_acc_len++] = b;
            if (g_acc_len < kFrameLen)
                return;

            g_acc_len = 0;
            std::uint8_t variant = 0;
            if (!verifyCrc(g_acc, variant))
            {
                ++g_bad_crc;
                return;
            }
            g_crc_variant = variant;
            publishFrame(g_acc);
        }
    }
}
#endif
