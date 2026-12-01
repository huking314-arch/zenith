#include "logging.h"

#include "main.h"
#include "usart.h"
#include "cmsis_os2.h"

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
    osMutexId_t g_log_mutex = nullptr;

#ifdef ROTATE_LOG_BUFFER
    static constexpr size_t kRotateLogSize = 8192;
    __attribute__((section(".RAM_D2"), aligned(32))) RotatingLogBuffer<kRotateLogSize> g_rotate_log;
    static bool g_rotate_log_ready = false;
#endif

    void ensure_log_mutex()
    {
        if (g_log_mutex == nullptr && osKernelGetState() == osKernelRunning)
        {
            g_log_mutex = osMutexNew(nullptr);
        }

#ifdef ROTATE_LOG_BUFFER
        if (!g_rotate_log_ready)
        {
            std::memset(&g_rotate_log, 0, sizeof(g_rotate_log));
            g_rotate_log_ready = true;
        }
#endif
    }

    void wait_tx_ready()
    {
        while (g_huart->gState == HAL_UART_STATE_BUSY_TX)
        {
            osDelay(5);
        }
    }

    void transmit_dma(const char* str, int len)
    {
        if (str == nullptr || len <= 0)
        {
            return;
        }

        ensure_log_mutex();
        const bool use_mutex = (g_log_mutex != nullptr);
        if (use_mutex && osMutexAcquire(g_log_mutex, 1000) != osOK)
        {
            return;
        }

        size_t offset = 0;
        size_t remaining = static_cast<size_t>(len);
        while (remaining > 0)
        {
            const size_t chunk = (remaining > LOG_BUF_SIZE) ? LOG_BUF_SIZE : remaining;

            wait_tx_ready();
            std::memcpy(g_dma_tx_buf, str + offset, chunk);
            if (HAL_UART_Transmit_DMA(g_huart, g_dma_tx_buf, static_cast<uint16_t>(chunk)) != HAL_OK)
            {
                break;
            }

            offset += chunk;
            remaining -= chunk;
        }

        /* Keep the whole message contiguous on UART before another producer can reuse the DMA buffer */
        wait_tx_ready();

        if (use_mutex)
        {
            (void)osMutexRelease(g_log_mutex);
        }
    }

#ifdef ROTATE_LOG_BUFFER
    void push_rotate_log(const char* str, int len)
    {
        if (str == nullptr || len <= 0) return;

        ensure_log_mutex();
        const bool use_mutex = (g_log_mutex != nullptr);
        if (use_mutex && osMutexAcquire(g_log_mutex, 1000) != osOK) return;

        g_rotate_log.push(reinterpret_cast<const uint8_t*>(str), static_cast<uint16_t>(len));

        if (use_mutex) (void)osMutexRelease(g_log_mutex);
    }
#endif

    void log_fmt(const char* fmt, std::va_list args)
    {
        int n = std::vsnprintf(g_log_buf, LOG_BUF_SIZE, fmt, args);

        if (n > 0)
        {
            int total = n;
            if (total < static_cast<int>(LOG_BUF_SIZE))
            {
                if (total + 2 <= static_cast<int>(LOG_BUF_SIZE))
                {
                    g_log_buf[total] = '\r';
                    g_log_buf[total + 1] = '\n';
                    total += 2;
                }
            }
            else
            {
                total = static_cast<int>(LOG_BUF_SIZE) - 1;
            }

            transmit_dma(g_log_buf, total);

#ifdef ROTATE_LOG_BUFFER
            push_rotate_log(g_log_buf, total);
#endif
        }
    }
} // namespace

void log_raw(const char* str, int len)
{
    if (str == nullptr)
    {
        return;
    }
    if (len < 0)
    {
        len = static_cast<int>(std::strlen(str));
    }
    transmit_dma(str, len);

#ifdef ROTATE_LOG_BUFFER
    push_rotate_log(str, len);
#endif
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
    ensure_log_mutex();
    const bool use_mutex = (g_log_mutex != nullptr);
    if (use_mutex && osMutexAcquire(g_log_mutex, 1000) != osOK) return;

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

    if (use_mutex) (void)osMutexRelease(g_log_mutex);

    buf[written] = '\0';
    if (out_len) *out_len = written;
#else
    const char* msg = "(ROTATE_LOG_BUFFER disabled)\n";
    while (*msg && written < buf_size - 1) buf[written++] = *msg++;
    buf[written] = '\0';
    if (out_len) *out_len = written;
#endif
}
