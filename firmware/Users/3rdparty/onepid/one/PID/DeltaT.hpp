/**
 * @file DeltaT.hpp
 * @brief 提供一个工具类来计算两次调用之间的时间差。
 * @author MoonFeather
 * @date 2025-06-26
 */
#ifndef DELTAT_HPP
#define DELTAT_HPP

#include "Arithmetic.hpp"

#include <cstdint>

#ifdef __ZEPHYR__
// Zephyr — k_cycle_get() 高精度周期计数器
#elif defined(STM32H723xx)
// STM32 — HAL_GetTick() 毫秒分辨率
#include "main.h"
#else
// Linux / 其他 — std::chrono
#include <chrono>
#endif

namespace one::pid {
/**
 * @class DeltaT
 * @brief 一个用于计算时间增量 (delta time) 的工具类。
 * @tparam T 计算结果的数据类型，必须是算术类型。
 * @details
 * 每次调用 `getDeltaMS()` 方法时，它会返回自上次调用以来经过的时间（以毫秒为单位）。
 */
template <Arithmetic T = float> class DeltaT {
  public:
    /**
     * @brief 构造函数，初始化计时器。
     */
    DeltaT() {
#ifdef __ZEPHYR__
#ifdef CONFIG_TIMER_HAS_64BIT_CYCLE_COUNTER
        last_time_cycles = k_cycle_get_64();
#else
        last_time_cycles = k_cycle_get_32();
#endif
#elif defined(STM32H723xx)
        last_time_ms = HAL_GetTick();
#else
        last_time = std::chrono::steady_clock::now();
#endif
    }

    /**
     * @brief 获取自上次调用以来经过的时间。
     * @return T类型的值，表示经过的毫秒数。
     */
    T getDeltaMS() {
#ifdef __ZEPHYR__
#ifdef CONFIG_TIMER_HAS_64BIT_CYCLE_COUNTER
        const uint64_t current_cycles = k_cycle_get_64();
#else
        const uint32_t current_cycles = k_cycle_get_32();
#endif
        const auto delta_cycles = current_cycles - last_time_cycles;
        last_time_cycles = current_cycles;

        double ms_value = delta_cycles * 1000.0 / CONFIG_SYS_CLOCK_HW_CYCLES_PER_SEC;

        if constexpr (std::is_integral_v<T>) {
            return ms_value < 1.0 ? (delta_cycles > 0 ? 1 : 0)
                                  : static_cast<T>(ms_value);
        } else {
            return static_cast<T>(ms_value);
        }
#elif defined(STM32H723xx)
        const uint32_t now = HAL_GetTick();
        const uint32_t delta = now - last_time_ms;
        last_time_ms = now;
        return static_cast<T>(delta);
#else
        const auto now = std::chrono::steady_clock::now();
        const std::chrono::duration<T, std::milli> delta = now - last_time;
        last_time = now;
        return delta.count();
#endif
    }

    /**
     * @brief 重置计时器。
     */
    void reset() {
#ifdef __ZEPHYR__
#ifdef CONFIG_TIMER_HAS_64BIT_CYCLE_COUNTER
        last_time_cycles = k_cycle_get_64();
#else
        last_time_cycles = k_cycle_get_32();
#endif
#elif defined(STM32H723xx)
        last_time_ms = HAL_GetTick();
#else
        last_time = std::chrono::steady_clock::now();
#endif
    }

  private:
#ifdef __ZEPHYR__
#ifdef CONFIG_TIMER_HAS_64BIT_CYCLE_COUNTER
    uint64_t last_time_cycles;
#else
    uint32_t last_time_cycles;
#endif
#elif defined(STM32H723xx)
    uint32_t last_time_ms;
#else
    std::chrono::time_point<std::chrono::steady_clock> last_time;
#endif
};
} // namespace one::pid

#endif // DELTAT_HPP
