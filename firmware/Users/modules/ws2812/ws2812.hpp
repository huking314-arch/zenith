#ifndef INC_4PI_WS2812_HPP
#define INC_4PI_WS2812_HPP

#ifdef __cplusplus
#include <cstdint>
#else
#include <stdint.h>
#endif

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 初始化 WS2812 DMA 缓冲区。
 * @note 请在 MX_SPI6_Init() 之后调用。
 */
void ws2812_init(void);

/**
 * @brief 设置板载 WS2812 颜色（不立即发送）。
 * @param r 红色 (0-255)
 * @param g 绿色 (0-255)
 * @param b 蓝色 (0-255)
 */
void ws2812_set_color(uint8_t r, uint8_t g, uint8_t b);

/**
 * @brief 通过 SPI6+BDMA 发送当前颜色。
 * @return 1 表示成功启动 DMA；0 表示 SPI 正忙。
 */
int ws2812_update(void);

/**
 * @brief 阻塞等待 SPI/BDMA 传输完成。
 */
void ws2812_wait_ready(void);

/**
 * @brief 查询 SPI/BDMA 是否处于忙状态。
 * @return 1 表示忙；0 表示空闲。
 */
int ws2812_is_busy(void);

#ifdef __cplusplus
}
#endif

#endif // INC_4PI_WS2812_HPP
