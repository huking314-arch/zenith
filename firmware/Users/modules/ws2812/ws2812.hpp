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
 * @brief 鍒濆鍖?WS2812 DMA 缂撳啿鍖恒€?
 * @note 璇峰湪 MX_SPI6_Init() 涔嬪悗璋冪敤銆?
 */
void ws2812_init(void);

/**
 * @brief 璁剧疆鏉胯浇 WS2812 棰滆壊锛堜笉绔嬪嵆鍙戦€侊級銆?
 * @param r 绾㈣壊 (0-255)
 * @param g 缁胯壊 (0-255)
 * @param b 钃濊壊 (0-255)
 */
void ws2812_set_color(uint8_t r, uint8_t g, uint8_t b);

/**
 * @brief 閫氳繃 SPI6+BDMA 鍙戦€佸綋鍓嶉鑹层€?
 * @return 1 琛ㄧず鎴愬姛鍚姩 DMA锛? 琛ㄧず SPI 姝ｅ繖銆?
 */
int ws2812_update(void);

/**
 * @brief 闃诲绛夊緟 SPI/BDMA 浼犺緭瀹屾垚銆?
 */
void ws2812_wait_ready(void);

/**
 * @brief 鏌ヨ SPI/BDMA 鏄惁澶勪簬蹇欑姸鎬併€?
 * @return 1 琛ㄧず蹇欙紱0 琛ㄧず绌洪棽銆?
 */
int ws2812_is_busy(void);

#ifdef __cplusplus
}
#endif

#endif // INC_4PI_WS2812_HPP
