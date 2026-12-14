#pragma once

// 裁判系统自定义 UI 的图形基元（发送端）
//
// 依据《RoboMaster 2027 机甲大师高校系列赛通信协议 V1.0.0》：
//   - 自定义 UI 走主命令码 0x0301（机器人交互数据），不是 0x0101
//   - 子内容 ID：0x0100 删除图层，0x0101 单个图形，0x0110 字符图形
//   - 字符图形 = 15 字节图形配置 + 30 字节文本
//   - 坐标原点在左下角，右上角为 (1920, 1080)
//   - 0x0301 上行频率上限 30 Hz
//
// 本文件只管"怎么画"，不含任何业务逻辑；仪表盘见 ui_dashboard.hpp。
// 发送使用非阻塞 DMA：上一帧没发完就丢弃本帧，绝不在任务里阻塞。

#include "usart.h"

#include <atomic>
#include <cstdint>
#include <cstring>

namespace ui
{
    // ---- 协议常量 ----------------------------------------------------------
    constexpr std::uint16_t kSenderId = 1;        // 机器人 ID（与主控一致）
    constexpr std::uint16_t kReceiverId = 0x0101; // 己方选手端
    constexpr std::uint8_t kSof = 0xA5;

    /// 颜色（协议 11.4）
    enum Color : std::uint8_t
    {
        kOwn = 0,     ///< 己方色（红方显示红色）
        kYellow = 1,
        kGreen = 2,
        kOrange = 3,
        kPurple = 4,
        kPink = 5,
        kCyan = 6,
        kBlack = 7,
        kWhite = 8,
    };

    /// 图形类型（协议 11.4）
    enum FigureType : std::uint8_t
    {
        kLine = 0,
        kRect = 1,
        kCircle = 2,
        kEllipse = 3,
        kArc = 4,
        kFloat = 5,
        kInt = 6,
        kChar = 7,
    };

    /// 操作类型
    enum Operate : std::uint8_t
    {
        kAdd = 1,
        kModify = 2,
        kDelete = 3,
    };

    namespace detail
    {
        // ---- 发送诊断（供 shell 的 ui 命令读取）----
        inline std::atomic<std::uint32_t> g_attempts{0};
        inline std::atomic<std::uint32_t> g_ok{0};
        inline std::atomic<std::uint32_t> g_fail{0};
        inline std::atomic<std::uint32_t> g_aborts{0};   // 保留字段，恒为 0
        inline std::atomic<std::uint32_t> g_last_rc{0xFF};
        // true = 用阻塞发送（独立任务里），false = 用 TX DMA（中断/高优先级上下文）
        inline std::atomic<bool> g_blocking{false};

        // CRC8：裁判系统用的是**非反射**版（多项式 0x31，初值 0xFF，不取反）。
        // 注意不要和 CRC16 的反射版（0x8408）混淆。
        inline std::uint8_t crc8(const std::uint8_t* p, std::size_t n)
        {
            std::uint8_t crc = 0xFF;
            for (std::size_t i = 0; i < n; ++i)
            {
                crc ^= p[i];
                for (int b = 0; b < 8; ++b)
                    crc = (crc & 0x80u) ? static_cast<std::uint8_t>((crc << 1) ^ 0x31u)
                                        : static_cast<std::uint8_t>(crc << 1);
            }
            return crc;
        }

        inline std::uint16_t crc16(const std::uint8_t* p, std::size_t n)
        {
            std::uint16_t crc = 0xFFFF;
            for (std::size_t i = 0; i < n; ++i)
            {
                crc ^= p[i];
                for (int b = 0; b < 8; ++b)
                    crc = (crc & 0x0001u) ? static_cast<std::uint16_t>((crc >> 1) ^ 0x8408u)
                                          : static_cast<std::uint16_t>(crc >> 1);
            }
            return crc;
        }

        /// 图形配置（15 字节）：按位域手工拼装，避免依赖编译器位域布局。
        struct Figure
        {
            std::uint8_t name[3]{};
            std::uint32_t operate_type = 1;
            std::uint32_t figure_type = 7;
            std::uint32_t layer = 0;
            std::uint32_t color = 1;
            std::uint32_t details_a = 20;
            std::uint32_t details_b = 0;
            std::uint32_t width = 2;
            std::uint32_t start_x = 0;
            std::uint32_t start_y = 0;
            std::uint32_t details_c = 0;
            std::uint32_t details_d = 0;
            std::uint32_t details_e = 0;
        };

        /// 把位域打包成 15 字节（3 字节名字 + 12 字节位域），按协议位序自低到高。
        ///   word0 (bits  0-31): operate(3) type(3) layer(4) color(4) details_a(9) details_b(9)
        ///   word1 (bits 32-63): width(10) start_x(11) start_y(11)
        ///   word2 (bits 64-95): details_c(10) details_d(11) details_e(11)
        inline void packFigure(const Figure& f, std::uint8_t* out)
        {
            out[0] = f.name[0];
            out[1] = f.name[1];
            out[2] = f.name[2];

            const std::uint32_t w0 =
                ((f.operate_type & 0x7u)        <<  0) |
                ((f.figure_type  & 0x7u)        <<  3) |
                ((f.layer        & 0xFu)        <<  6) |
                ((f.color        & 0xFu)        << 10) |
                ((f.details_a    & 0x1FFu)      << 14) |
                ((f.details_b    & 0x1FFu)      << 23);
            const std::uint32_t w1 =
                ((f.width        & 0x3FFu)      <<  0) |
                ((f.start_x      & 0x7FFu)      << 10) |
                ((f.start_y      & 0x7FFu)      << 21);
            const std::uint32_t w2 =
                ((f.details_c    & 0x3FFu)      <<  0) |
                ((f.details_d    & 0x7FFu)      << 10) |
                ((f.details_e    & 0x7FFu)      << 21);

            out[ 3] = static_cast<std::uint8_t>((w0      ) & 0xFFu);
            out[ 4] = static_cast<std::uint8_t>((w0 >>  8) & 0xFFu);
            out[ 5] = static_cast<std::uint8_t>((w0 >> 16) & 0xFFu);
            out[ 6] = static_cast<std::uint8_t>((w0 >> 24) & 0xFFu);
            out[ 7] = static_cast<std::uint8_t>((w1      ) & 0xFFu);
            out[ 8] = static_cast<std::uint8_t>((w1 >>  8) & 0xFFu);
            out[ 9] = static_cast<std::uint8_t>((w1 >> 16) & 0xFFu);
            out[10] = static_cast<std::uint8_t>((w1 >> 24) & 0xFFu);
            out[11] = static_cast<std::uint8_t>((w2      ) & 0xFFu);
            out[12] = static_cast<std::uint8_t>((w2 >>  8) & 0xFFu);
            out[13] = static_cast<std::uint8_t>((w2 >> 16) & 0xFFu);
            out[14] = static_cast<std::uint8_t>((w2 >> 24) & 0xFFu);
        }

        inline bool sendFrame(std::uint16_t cmd_id, const std::uint8_t* data, std::uint16_t len)
        {
            // 帧：A5 | len(2) | seq | CRC8 | cmd(2) | data | CRC16(2)
            // DMA 期间缓冲必须常驻，所以用 static
            static std::uint8_t frame[160];
            static std::uint8_t seq = 0;

            for (int i = 0; i < 160; ++i) frame[i] = 0;

            frame[0] = kSof;
            frame[1] = static_cast<std::uint8_t>(len & 0xFFu);
            frame[2] = static_cast<std::uint8_t>((len >> 8) & 0xFFu);
            frame[3] = seq++;
            frame[4] = crc8(frame, 4);
            frame[5] = static_cast<std::uint8_t>(cmd_id & 0xFFu);
            frame[6] = static_cast<std::uint8_t>((cmd_id >> 8) & 0xFFu);
            for (std::uint16_t i = 0; i < len; ++i)
                frame[7 + i] = data[i];

            const std::uint16_t crc = crc16(frame, static_cast<std::size_t>(7 + len));
            frame[7 + len] = static_cast<std::uint8_t>(crc & 0xFFu);
            frame[8 + len] = static_cast<std::uint8_t>((crc >> 8) & 0xFFu);

            const std::uint16_t total = static_cast<std::uint16_t>(9 + len);

            // 非阻塞：直接交给 HAL，失败就丢帧（UI 是低频刷新，丢帧无影响）。
            //
            // ⚠️ 这里**绝对不能**调用 HAL_UART_AbortTransmit 做"恢复"：
            // STM32H7 的 UART_AbortTransmit 会把 gState **和 RxState** 一起清成
            // READY，并清掉 ReceptionType，等于把裁判系统接收的 DMA 一起干掉
            // （实测：一开 UI，referee 的 rx_bytes 就再也不增长）。
            //
            // HAL_BUSY 是正常现象：每帧 60 字节 @115200 需要约 6 ms，发送太密时
            // 下一帧本来就该丢。发送节奏由 ui_dashboard 控制（每 50 ms 一帧）。
            g_attempts.fetch_add(1U, std::memory_order_relaxed);
            HAL_StatusTypeDef rc;
            if (g_blocking.load(std::memory_order_relaxed))
            {
                // 独立低优先级任务里用阻塞发送：60 字节 @115200 ≈ 5.2 ms，
                // 20 Hz 刷新下完全可接受，且不依赖 TX DMA 的完成中断。
                rc = HAL_UART_Transmit(&huart1, frame, total, 20U);
            }
            else
            {
                rc = HAL_UART_Transmit_DMA(&huart1, frame, total);
            }
            g_last_rc.store(static_cast<std::uint32_t>(rc), std::memory_order_relaxed);
            if (rc == HAL_OK)
            {
                g_ok.fetch_add(1U, std::memory_order_relaxed);
                return true;
            }
            g_fail.fetch_add(1U, std::memory_order_relaxed);
            return false;
        }

        /// 组装 6 字节交互数据头 + 调用方数据
        inline std::uint8_t* header(std::uint8_t* payload, std::uint16_t data_cmd_id)
        {
            payload[0] = static_cast<std::uint8_t>(data_cmd_id & 0xFFu);
            payload[1] = static_cast<std::uint8_t>((data_cmd_id >> 8) & 0xFFu);
            payload[2] = static_cast<std::uint8_t>(kSenderId & 0xFFu);
            payload[3] = static_cast<std::uint8_t>((kSenderId >> 8) & 0xFFu);
            payload[4] = static_cast<std::uint8_t>(kReceiverId & 0xFFu);
            payload[5] = static_cast<std::uint8_t>((kReceiverId >> 8) & 0xFFu);
            return payload + 6;
        }
    } // namespace detail

    // ---- 对外图形接口 ------------------------------------------------------

    /// 字符图形（0x0110）：15 字节配置 + 30 字节文本
    inline bool drawText(std::uint8_t layer, std::uint8_t color, const char* name3,
                         std::uint16_t x, std::uint16_t y, std::uint8_t font_size,
                         const char* text, std::uint8_t operate = detail::Figure{}.operate_type)
    {
        using namespace detail;

        std::size_t n = 0;
        while (text[n] != '\0' && n < 30)
            ++n;

        std::uint8_t payload[6 + 45]{};
        std::uint8_t* fig_out = header(payload, 0x0110);

        Figure f{};
        f.name[0] = static_cast<std::uint8_t>(name3[0]);
        f.name[1] = static_cast<std::uint8_t>(name3[1]);
        f.name[2] = static_cast<std::uint8_t>(name3[2]);
        f.operate_type = operate;
        f.figure_type = kChar;
        f.layer = layer;
        f.color = color;
        f.details_a = font_size;
        f.details_b = static_cast<std::uint32_t>(n);
        f.start_x = x;
        f.start_y = y;

        packFigure(f, fig_out);
        for (std::size_t i = 0; i < n; ++i)
            fig_out[15 + i] = static_cast<std::uint8_t>(text[i]);

        return sendFrame(0x0301, payload, static_cast<std::uint16_t>(6 + 45));
    }

    /// 单图形（0x0101）：直线 / 矩形 / 正圆，end 或半径按类型解释
    inline bool drawShape(std::uint8_t layer, std::uint8_t color, const char* name3,
                          std::uint8_t figure_type, std::uint16_t x, std::uint16_t y,
                          std::uint16_t d, std::uint16_t e, std::uint16_t width,
                          std::uint8_t operate = detail::Figure{}.operate_type)
    {
        using namespace detail;

        std::uint8_t payload[6 + 15]{};
        std::uint8_t* fig_out = header(payload, 0x0101);

        Figure f{};
        f.name[0] = static_cast<std::uint8_t>(name3[0]);
        f.name[1] = static_cast<std::uint8_t>(name3[1]);
        f.name[2] = static_cast<std::uint8_t>(name3[2]);
        f.operate_type = operate;
        f.figure_type = figure_type;
        f.layer = layer;
        f.color = color;
        f.width = width;
        f.start_x = x;
        f.start_y = y;
        f.details_d = d;
        f.details_e = e;

        packFigure(f, fig_out);
        return sendFrame(0x0301, payload, static_cast<std::uint16_t>(6 + 15));
    }

    /// 删除整层（0x0100）
    inline bool deleteLayer(std::uint8_t layer)
    {
        using namespace detail;
        std::uint8_t payload[8]{};
        (void)header(payload, 0x0100);
        payload[6] = 1;   // 删除图层
        payload[7] = layer;
        return sendFrame(0x0301, payload, 8);
    }

    // ---- 发送诊断接口 ------------------------------------------------------
    struct SendStats
    {
        std::uint32_t attempts;
        std::uint32_t ok;
        std::uint32_t fail;
        std::uint32_t aborts;
        std::uint32_t last_rc;      ///< 最近一次 HAL 返回值（0=OK 1=ERROR 2=BUSY 3=TIMEOUT）
        std::uint32_t g_state;      ///< huart1.gState（调试用）
        std::uint32_t rx_state;     ///< huart1.RxState
        bool dma_tx_linked;         ///< hdmatx 是否已挂上
    };

    [[nodiscard]] inline SendStats stats()
    {
        return {detail::g_attempts.load(), detail::g_ok.load(),
                detail::g_fail.load(), detail::g_aborts.load(),
                detail::g_last_rc.load(), huart1.gState, huart1.RxState,
                huart1.hdmatx != nullptr};
    }

    /// 选择发送方式：true = 阻塞（在独立任务里用），false = DMA
    inline void setBlocking(bool on)
    {
        detail::g_blocking.store(on, std::memory_order_relaxed);
    }
} // namespace ui
