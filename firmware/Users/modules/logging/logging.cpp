#include "logging.h"

#include "main.h"
#include "usart.h"
#include "cmsis_os2.h"

#include <atomic>
#include <algorithm>
#include <cstdarg>
#include <cstring>
#include <cstdio>

#ifdef ROTATE_LOG_BUFFER
#include "RotateLogBuf.hpp"
#endif

namespace
{
    UART_HandleTypeDef* g_huart = &huart10;

    constexpr size_t LOG_BUF_SIZE = 256;
    char g_log_buf[LOG_BUF_SIZE];
    __attribute__((section(".RAM_D2"), aligned(32))) uint8_t g_dma_tx_buf[LOG_BUF_SIZE];
    // All text producers use a try-lock, including formatting. Never spin if
    // a higher-priority control task interrupts the current writer.
    std::atomic_flag busy = ATOMIC_FLAG_INIT;
    std::atomic<unsigned> dropped{0};
    std::atomic<bool> streaming{false};
    std::atomic_flag uart_busy = ATOMIC_FLAG_INIT;
    struct Guard {
        bool owns = !busy.test_and_set(std::memory_order_acquire);
        ~Guard() { if (owns) busy.clear(std::memory_order_release); }
    };
    constexpr size_t capacity = 4096;
    __attribute__((section(".RAM_D2"))) char fifo[capacity];
    size_t tail = 0, used = 0;
#ifdef ROTATE_LOG_BUFFER
    __attribute__((section(".RAM_D2"), aligned(32))) RotatingLogBuffer<8192> g_rotate_log;
#endif

    void enqueue(const char* data, size_t len)
    {
#ifdef ROTATE_LOG_BUFFER
        if (len <= UINT16_MAX)
            g_rotate_log.push(reinterpret_cast<const uint8_t*>(data), static_cast<uint16_t>(len));
#endif
        if (streaming.load()) return;
        if (len > capacity - used) { ++dropped; return; }
        const size_t start = (tail + used) % capacity;
        const size_t first = std::min(len, capacity - start);
        std::memcpy(fifo + start, data, first);
        std::memcpy(fifo, data + first, len - first);
        used += len;
    }

    void log_fmt(const char* fmt, std::va_list args)
    {
        Guard guard;
        if (!guard.owns) { ++dropped; return; }
        int n = std::vsnprintf(g_log_buf, LOG_BUF_SIZE - 1, fmt, args);
        if (n <= 0) return;
        size_t len = std::min(static_cast<size_t>(n), LOG_BUF_SIZE - 2);
        g_log_buf[len++] = '\r';
        g_log_buf[len++] = '\n';
        enqueue(g_log_buf, len);
    }
}

void log_raw(const char* str, int len)
{
    if (!str) return;
    Guard guard;
    if (!guard.owns) { ++dropped; return; }
    enqueue(str, len < 0 ? std::strlen(str) : static_cast<size_t>(len));
}

unsigned log_dropped() { return dropped.load(); }

// Mode changes and log_service run on the same shell task.
void log_stream_mode(int enabled)
{
    streaming.store(enabled != 0);
}

int log_stream_acquire()
{
    if (uart_busy.test_and_set(std::memory_order_acquire)) return 0;
    if (streaming.load() && g_huart->gState == HAL_UART_STATE_READY) return 1;
    log_stream_release();
    return 0;
}

void log_stream_release()
{
    uart_busy.clear(std::memory_order_release);
}

void log_service()
{
    Guard guard;
    if (!guard.owns) return;
    if (streaming.load()) { used = 0; return; }
    if (!used || g_huart->gState != HAL_UART_STATE_READY) return;
    if (uart_busy.test_and_set(std::memory_order_acquire)) return;
    const size_t n = std::min({used, capacity - tail, LOG_BUF_SIZE});
    std::memcpy(g_dma_tx_buf, fifo + tail, n);
    if (HAL_UART_Transmit_DMA(g_huart, g_dma_tx_buf, static_cast<uint16_t>(n)) == HAL_OK)
    {
        tail = (tail + n) % capacity;
        used -= n;
    }
    log_stream_release();
}

void log_inf(const char* fmt, ...)
{
    std::va_list args;
    va_start(args, fmt);
    log_fmt(fmt, args);
    va_end(args);
}

void log_wrn(const char* fmt, ...)
{
    std::va_list args;
    va_start(args, fmt);
    log_fmt(fmt, args);
    va_end(args);
}

void log_err(const char* fmt, ...)
{
    std::va_list args;
    va_start(args, fmt);
    log_fmt(fmt, args);
    va_end(args);
}

void log_dbg(const char* fmt, ...)
{
    std::va_list args;
    va_start(args, fmt);
    log_fmt(fmt, args);
    va_end(args);
}

void log_dump_all(char* buf, size_t buf_size, size_t* out_len)
{
    size_t written = 0;
    if (out_len) *out_len = 0;

#ifdef ROTATE_LOG_BUFFER
    Guard guard;
    if (!guard.owns || !buf || !buf_size) return;

    g_rotate_log.dump([&](const uint8_t* data, uint16_t len)
    {
        for (uint16_t i = 0; i < len && written < buf_size - 1; i++)
        {
            if (data[i] == '\r') continue;
            buf[written++] = static_cast<char>(data[i]);
        }
        if (written > 0 && buf[written - 1] != '\n' && written < buf_size - 1)
        {
            buf[written++] = '\n';
        }
    });



    buf[written] = '\0';
    if (out_len) *out_len = written;
#else
    const char* msg = "(ROTATE_LOG_BUFFER disabled)\n";
    while (*msg && written < buf_size - 1) buf[written++] = *msg++;
    buf[written] = '\0';
    if (out_len) *out_len = written;
#endif
}
