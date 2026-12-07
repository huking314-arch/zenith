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

        /// 把位域打包成 12 字节（3 字节名字之后的部分），按协议位序自低到高。
        inline void packFigure(const Figure& f, std::uint8_t* out)
        {
            out[0] = f.name[0];
            out[1] = f.name[1];
            out[2] = f.name[2];

            std::uint64_t bits = 0;
            std::uint32_t shift = 0;
            auto put = [&](std::uint32_t value, std::uint32_t width) {
                bits |= (static_cast<std::uint64_t>(value) & ((1ull << width) - 1ull)) << shift;
                shift += width;
            };
            put(f.operate_type, 3);
            put(f.figure_type, 3);
            put(f.layer, 4);
            put(f.color, 4);
            put(f.details_a, 9);
            put(f.details_b, 9);
            put(f.width, 10);
            put(f.start_x, 11);
            put(f.start_y, 11);
            put(f.details_c, 10);
            put(f.details_d, 11);
            put(f.details_e, 11);

            // 共 96 位 = 12 字节，小端输出
            for (int i = 0; i < 12; ++i)
                out[3 + i] = static_cast<std::uint8_t>((bits >> (8 * i)) & 0xFFu);
        }

        inline bool sendFrame(std::uint16_t cmd_id, const std::uint8_t* data, std::uint16_t len)
        {
            // 帧：A5 | len(2) | seq | CRC8 | cmd(2) | data | CRC16(2)
            std::uint8_t frame[160]{};
            static std::uint8_t seq = 0;

            const std::uint16_t data_length = static_cast<std::uint16_t>(len + 2);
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
            return HAL_UART_Transmit(&huart1, frame, total, 20) == HAL_OK;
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
