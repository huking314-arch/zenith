#pragma once

#include <cstdint>

namespace referee_ui {

/// Send one custom UI text frame through USART1 DMA. Returns false if DMA is busy.
bool drawText(std::uint8_t layer, std::uint8_t color, const char* name3,
              std::uint16_t x, std::uint16_t y, std::uint8_t font_size,
              const char* text);

bool deleteLayer(std::uint8_t layer);

} // namespace referee_ui
