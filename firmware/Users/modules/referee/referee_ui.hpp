#pragma once

// 裁判系统自定义 UI（发送端，最小可用版本）
//
// 依据《RoboMaster 2027 机甲大师高校系列赛通信协议 V1.0.0》：
//   - 自定义 UI 走主命令码 0x0301（机器人交互数据），不是 0x0101
//   - data_cmd_id = 0x0110 绘制字符图形（15 字节图形配置 + 30 字节文本）
//   - 坐标原点在左下角，右上角为 (1920, 1080)
//   - 0x0301 上行频率上限 30 Hz
//
// 本文件是 header-only，避免动 CMake。

#include "usart.h"

#include <cstdint>
#include <cstring>

namespace referee_ui
{
    namespace detail
    {
        // 机器人 ID：红方 1 号（与主控模块一致）
        constexpr std::uint16_t kSenderId = 1;
        constexpr std::uint16_t kReceiverId = 0x0101;   // 己方选手端
        constexpr std::uint8_t kSof = 0xA5;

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
            std::uint32_t operate_type = 1; // 1 增加
            std::uint32_t figure_type = 7;  // 7 字符
            std::uint32_t layer = 0;
            std::uint32_t color = 1;        // 1 黄色
            std::uint32_t details_a = 20;   // 字符：字体大小
            std::uint32_t details_b = 0;    // 字符：字符长度
            std::uint32_t width = 2;
            std::uint32_t start_x = 0;
            std::uint32_t start_y = 0;
            std::uint32_t details_c = 0;
            std::uint32_t details_d = 0;
            std::uint32_t details_e = 0;
        };

        /// 把位域打包成 15 字节（3 字节名字 + 12 字节位域），按协议位序自低到高。
        /// 位域共 96 位，拆成三个 32 位字写入，避免 uint64_t 移位超过 63 位的 UB：
        ///   word0 (bits  0-31): operate_type(3) figure_type(3) layer(4) color(4) details_a(9) details_b(9)
        ///   word1 (bits 32-63): width(10) start_x(11) start_y(11)
        ///   word2 (bits 64-95): details_c(10) details_d(11) details_e(11)
        inline void packFigure(const Figure& f, std::uint8_t* out)
        {
            out[0] = f.name[0];
            out[1] = f.name[1];
            out[2] = f.name[2];

            // word0: bits 0-31
            const std::uint32_t w0 =
                ((f.operate_type & 0x7u)        <<  0) |
                ((f.figure_type  & 0x7u)        <<  3) |
                ((f.layer        & 0xFu)        <<  6) |
                ((f.color        & 0xFu)        << 10) |
                ((f.details_a    & 0x1FFu)      << 14) |
                ((f.details_b    & 0x1FFu)      << 23);
            // word1: bits 32-63
            const std::uint32_t w1 =
                ((f.width        & 0x3FFu)      <<  0) |
                ((f.start_x      & 0x7FFu)      << 10) |
                ((f.start_y      & 0x7FFu)      << 21);
            // word2: bits 64-95
            const std::uint32_t w2 =
                ((f.details_c    & 0x3FFu)      <<  0) |
                ((f.details_d    & 0x7FFu)      << 10) |
                ((f.details_e    & 0x7FFu)      << 21);

            // 小端写出，共 12 字节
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
            for (int i = 0; i < 160; ++i) frame[i] = 0;
            static std::uint8_t seq = 0;

            const std::uint16_t data_length = static_cast<std::uint16_t>(len);
            frame[0] = kSof;
            frame[1] = static_cast<std::uint8_t>(data_length & 0xFFu);
            frame[2] = static_cast<std::uint8_t>((data_length >> 8) & 0xFFu);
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
            // 非阻塞发送：上一帧还没发完就丢掉这一帧（UI 是 10 Hz 刷新，丢帧无影响）。
            // 绝不能在这里阻塞，否则会拖慢调用它的任务。
            if (huart1.gState != HAL_UART_STATE_READY)
                return false;
            return HAL_UART_Transmit_DMA(&huart1, frame, total) == HAL_OK;
        }
    }

    /// 绘制一行文字。name3 是 3 字节图形名（用于后续修改/删除）。
    /// x/y 为左下角起点的屏幕坐标（0,0 左下，(1920,1080) 右上）。
    inline bool drawText(std::uint8_t layer, std::uint8_t color, const char* name3,
                         std::uint16_t x, std::uint16_t y, std::uint8_t font_size,
                         const char* text)
    {
        using namespace detail;

        std::size_t n = 0;
        while (text[n] != '\0' && n < 30)
            ++n;

        std::uint8_t payload[6 + 45]{};
        // 交互数据头
        payload[0] = 0x10;
        payload[1] = 0x01;                       // data_cmd_id = 0x0110
        payload[2] = static_cast<std::uint8_t>(kSenderId & 0xFFu);
        payload[3] = static_cast<std::uint8_t>((kSenderId >> 8) & 0xFFu);
        payload[4] = static_cast<std::uint8_t>(kReceiverId & 0xFFu);
        payload[5] = static_cast<std::uint8_t>((kReceiverId >> 8) & 0xFFu);

        Figure f{};
        f.name[0] = static_cast<std::uint8_t>(name3[0]);
        f.name[1] = static_cast<std::uint8_t>(name3[1]);
        f.name[2] = static_cast<std::uint8_t>(name3[2]);
        f.layer = layer;
        f.color = color;
        f.details_a = font_size;
        f.details_b = static_cast<std::uint32_t>(n);
        f.start_x = x;
        f.start_y = y;

        packFigure(f, &payload[6]);
        for (std::size_t i = 0; i < n; ++i)
            payload[6 + 15 + i] = static_cast<std::uint8_t>(text[i]);

        return sendFrame(0x0301, payload, static_cast<std::uint16_t>(6 + 45));
    }

    /// 删除整个图层。
    inline bool deleteLayer(std::uint8_t layer)
    {
        using namespace detail;
        std::uint8_t payload[8]{};
        payload[0] = 0x00;
        payload[1] = 0x01;                       // 0x0100 删除图层
        payload[2] = static_cast<std::uint8_t>(kSenderId & 0xFFu);
        payload[3] = static_cast<std::uint8_t>((kSenderId >> 8) & 0xFFu);
        payload[4] = static_cast<std::uint8_t>(kReceiverId & 0xFFu);
        payload[5] = static_cast<std::uint8_t>((kReceiverId >> 8) & 0xFFu);
        payload[6] = 1;                          // 删除图层
        payload[7] = layer;
        return sendFrame(0x0301, payload, 8);
    }

    /// 链路自检：画一个 "Y"。能在客户端看到就说明发送通路正确。
    inline bool selfTest()
    {
        return drawText(0, 1, "tst", 100, 900, 40, "Y");
    }
}
