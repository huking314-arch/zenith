#pragma once

#include "stm32h7xx_hal.h"
#include <cstdint>
#include <span>

// Student skeleton: init() starts circular RX DMA in aligned STM32H7 .RAM_D2
// storage. After successful init(), poll() extracts new bytes from the ring.
// Chassis TODOs: implement feedBytes(), normalizeStick(), packet-to-state
// mapping, and timeout/fail-safe clearing. Until then both states stay offline.
namespace remote
{
    struct Config
    {
        UART_HandleTypeDef* uart;
        uint32_t timeout_ms = 500;
        float stick_deadband = 0.03f;
    };

    bool init(const Config& cfg);
    void poll();
    void feedBytes(std::span<const uint8_t> bytes);
    [[nodiscard]] float normalizeStick(uint16_t raw, float deadband = 0.03f);
}
