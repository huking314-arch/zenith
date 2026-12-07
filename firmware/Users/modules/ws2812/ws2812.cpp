#include "ws2812.hpp"
#include "spi.h"
#include <cstring>

#include "cmsis_os2.h"

// -----------------------------------------------------------------------------
// WS2812B timing with SPI6 @ ~6 MHz
// -----------------------------------------------------------------------------
// 8 SPI bits (1 byte) encode 1 WS2812 bit, duration ~1.3 us
//
// Match the Zephyr config that is known to light this board:
//   frame-format = TI
//   spi-one-frame = 0x70
//   spi-zero-frame = 0x40
// Reset:          0x00 = low level, keep > 50us
// -----------------------------------------------------------------------------
static constexpr uint8_t WS2812_LOGIC_1  = 0x70;
static constexpr uint8_t WS2812_LOGIC_0  = 0x40;
static constexpr uint8_t WS2812_RST_BYTE = 0x00;

static constexpr uint32_t WS2812_LED_COUNT      = 1;
static constexpr uint32_t WS2812_BYTES_PER_LED  = 24; // 24 WS2812 bits per LED
static constexpr uint32_t WS2812_RESET_PULSE_MS = 1;
static constexpr uint32_t WS2812_DATA_BUF_SIZE  = WS2812_BYTES_PER_LED * WS2812_LED_COUNT;

// BDMA can reliably read SRAM4 (RAM_D3) on H7; avoid DTCM for DMA source.
static uint8_t ws2812_tx_buf[WS2812_DATA_BUF_SIZE] __attribute__((section(".RAM_D3")));

// Current color
static uint8_t color_r = 0;
static uint8_t color_g = 0;
static uint8_t color_b = 0;
static int spi6_ti_mode_ready = 0;
static int ws2812_dma_inflight = 0;

static void ws2812_force_reset_pulse(void)
{
    GPIO_InitTypeDef gpio_init = {0};

    HAL_SPI_DeInit(&hspi6);

    gpio_init.Pin = GPIO_PIN_7;
    gpio_init.Mode = GPIO_MODE_OUTPUT_PP;
    gpio_init.Pull = GPIO_NOPULL;
    gpio_init.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOA, &gpio_init);
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_7, GPIO_PIN_RESET);

    HAL_Delay(WS2812_RESET_PULSE_MS);

    hspi6.Init.TIMode = SPI_TIMODE_ENABLE;
    (void)HAL_SPI_Init(&hspi6);
}

/**
 * @brief 灏?1 涓瓧鑺傜紪鐮佷负 8 涓?SPI 瀛楄妭锛圡SB first锛夈€?
 */
static void ws2812_encode_byte(uint8_t val, uint8_t *dst)
{
    for (int i = 7; i >= 0; --i) {
        *dst++ = (val & (1 << i)) ? WS2812_LOGIC_1 : WS2812_LOGIC_0;
    }
}

// static void ws2812_clean_dcache(void)
// {
// #if (__DCACHE_PRESENT == 1U)
//     const auto addr = reinterpret_cast<uintptr_t>(ws2812_tx_buf);
//     const uintptr_t aligned_addr = addr & ~static_cast<uintptr_t>(31U);
//     size_t size = WS2812_DATA_BUF_SIZE + (addr - aligned_addr);
//     size = (size + 31U) & ~static_cast<size_t>(31U);
//     SCB_CleanDCache_by_Addr(reinterpret_cast<uint32_t*>(aligned_addr), static_cast<int32_t>(size));
// #endif
// }

void ws2812_init(void)
{
    if (!spi6_ti_mode_ready) {
        hspi6.Init.TIMode = SPI_TIMODE_ENABLE;
        if (HAL_SPI_Init(&hspi6) == HAL_OK) {
            spi6_ti_mode_ready = 1;
        }
    }

    std::memset(ws2812_tx_buf, WS2812_RST_BYTE, WS2812_DATA_BUF_SIZE);
    color_r = 0;
    color_g = 0;
    color_b = 0;
}

void ws2812_set_color(uint8_t r, uint8_t g, uint8_t b)
{
    color_r = r;
    color_g = g;
    color_b = b;
}

int ws2812_update(void)
{
    if (!spi6_ti_mode_ready) {
        return 0;
    }
    if (ws2812_dma_inflight || HAL_SPI_GetState(&hspi6) != HAL_SPI_STATE_READY) {
        return 0;
    }

    uint8_t *p = ws2812_tx_buf;

    // WS2812B 鏁版嵁椤哄簭涓?GRB锛堝厛鍙戦€佺豢鑹诧紝鍐嶇孩鑹诧紝鏈€鍚庤摑鑹诧級
    ws2812_encode_byte(color_g, p); p += 8;
    ws2812_encode_byte(color_r, p); p += 8;
    ws2812_encode_byte(color_b, p); p += 8;

    // ws2812_clean_dcache();

    HAL_StatusTypeDef status = HAL_SPI_Transmit_DMA(&hspi6, ws2812_tx_buf, WS2812_DATA_BUF_SIZE);
    if (status != HAL_OK) {
        return 0;
    }
    ws2812_dma_inflight = 1;
    return 1;
}

void ws2812_wait_ready(void)
{
    while (HAL_SPI_GetState(&hspi6) != HAL_SPI_STATE_READY) {
        osDelay(1);
    }
    if (ws2812_dma_inflight) {
        ws2812_dma_inflight = 0;
        ws2812_force_reset_pulse();
    }
}

int ws2812_is_busy(void)
{
    return (HAL_SPI_GetState(&hspi6) != HAL_SPI_STATE_READY) ? 1 : 0;
}

