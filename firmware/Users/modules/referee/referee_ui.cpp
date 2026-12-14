#include "referee_ui.hpp"

#include "usart.h"

#include <algorithm>
#include <cstring>

namespace referee_ui {
namespace {
constexpr std::uint16_t kSenderId = 1;
constexpr std::uint16_t kReceiverId = 0x0101;
constexpr std::uint8_t kSof = 0xA5;

std::uint8_t crc8(const std::uint8_t* data, std::size_t size) {
    std::uint8_t crc = 0xFF;
    for (std::size_t i = 0; i < size; ++i) {
        crc ^= data[i];
        for (int bit = 0; bit < 8; ++bit)
            crc = (crc & 0x80U) ? static_cast<std::uint8_t>((crc << 1) ^ 0x31U)
                                 : static_cast<std::uint8_t>(crc << 1);
    }
    return crc;
}

std::uint16_t crc16(const std::uint8_t* data, std::size_t size) {
    std::uint16_t crc = 0xFFFF;
    for (std::size_t i = 0; i < size; ++i) {
        crc ^= data[i];
        for (int bit = 0; bit < 8; ++bit)
            crc = (crc & 1U) ? static_cast<std::uint16_t>((crc >> 1) ^ 0x8408U)
                              : static_cast<std::uint16_t>(crc >> 1);
    }
    return crc;
}

bool sendFrame(std::uint16_t command, const std::uint8_t* payload,
               std::uint16_t payload_size) {
    static std::uint8_t frame[160];
    static std::uint8_t sequence = 0;
    const std::size_t body_size = 7U + payload_size;
    const std::size_t total_size = body_size + 2U;
    if (total_size > sizeof(frame) || huart1.gState != HAL_UART_STATE_READY)
        return false;

    std::memset(frame, 0, sizeof(frame));
    frame[0] = kSof;
    frame[1] = static_cast<std::uint8_t>(payload_size);
    frame[2] = static_cast<std::uint8_t>(payload_size >> 8);
    frame[3] = sequence++;
    frame[4] = crc8(frame, 4);
    frame[5] = static_cast<std::uint8_t>(command);
    frame[6] = static_cast<std::uint8_t>(command >> 8);
    std::memcpy(frame + 7, payload, payload_size);
    const auto crc = crc16(frame, body_size);
    frame[body_size] = static_cast<std::uint8_t>(crc);
    frame[body_size + 1] = static_cast<std::uint8_t>(crc >> 8);
    return HAL_UART_Transmit_DMA(&huart1, frame, static_cast<std::uint16_t>(total_size)) == HAL_OK;
}

void put32(std::uint8_t* out, std::uint32_t value) {
    for (int i = 0; i < 4; ++i) out[i] = static_cast<std::uint8_t>(value >> (8 * i));
}
}

bool drawText(const std::uint8_t layer, const std::uint8_t color, const char* name3,
              const std::uint16_t x, const std::uint16_t y,
              const std::uint8_t font_size, const char* text) {
    if (!name3 || !text) return false;
    std::uint8_t payload[51]{};
    payload[0] = 0x10; payload[1] = 0x01;
    payload[2] = static_cast<std::uint8_t>(kSenderId);
    payload[4] = static_cast<std::uint8_t>(kReceiverId);
    payload[6] = static_cast<std::uint8_t>(name3[0]);
    payload[7] = static_cast<std::uint8_t>(name3[1]);
    payload[8] = static_cast<std::uint8_t>(name3[2]);
    const auto length = static_cast<std::uint32_t>(
        std::min<std::size_t>(std::strlen(text), 30U));
    const std::uint32_t word0 = 1U | (7U << 3) | ((layer & 0xFU) << 6) |
        ((color & 0xFU) << 10) | ((font_size & 0x1FFU) << 14) |
        ((length & 0x1FFU) << 23);
    const std::uint32_t word1 = 2U | ((static_cast<std::uint32_t>(x) & 0x7FFU) << 10) |
        ((static_cast<std::uint32_t>(y) & 0x7FFU) << 21);
    put32(payload + 9, word0);
    put32(payload + 13, word1);
    std::memcpy(payload + 21, text, length);
    return sendFrame(0x0301, payload, sizeof(payload));
}

bool deleteLayer(const std::uint8_t layer) {
    std::uint8_t payload[8] = {0x00, 0x01, static_cast<std::uint8_t>(kSenderId), 0,
                               static_cast<std::uint8_t>(kReceiverId), 0, 1, layer};
    return sendFrame(0x0301, payload, sizeof(payload));
}
} // namespace referee_ui
