#ifndef INC_4PI_LOGGING_H
#define INC_4PI_LOGGING_H

#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 发送原始数据到串口（DMA 方式）。阻塞等待上一帧 DMA TX 完成。
 * @param str 数据指针
 * @param len 数据长度，传 -1 表示 str 是以 '\0' 结尾的字符串，自动计算长度
 */
void log_raw(const char* str, int len);

void log_inf(const char* fmt, ...);
void log_wrn(const char* fmt, ...);
void log_err(const char* fmt, ...);
void log_dbg(const char* fmt, ...);

/**
 * @brief 从 rotate log buffer 读取所有日志，拼接到 buf 中（以换行分隔）。
 *        仅在 ROTATE_LOG_BUFFER 启用时有效，否则 out_len=0。
 * @param buf     输出缓冲区
 * @param buf_size 缓冲区大小
 * @param out_len 实际写入的字节数
 */
void log_dump_all(char* buf, size_t buf_size, size_t* out_len);

#ifdef __cplusplus
}
#endif

#endif //INC_4PI_LOGGING_H
