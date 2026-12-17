#ifndef INC_4PI_VOFA_TASK_HPP
#define INC_4PI_VOFA_TASK_HPP

#include <cstdint>

// JustFloat 数据流开关。VOFA 与 Shell 共用 USB CDC（COM21），
// 同时打开会让两边都是乱码，所以默认关闭。
#define VOFA_MODE_OFF 0
#define VOFA_MODE_ON  1
#define VOFA_MODE_POWER 2   // 精简功率视图：8 通道

#ifdef __cplusplus
extern "C" {
#endif

void StartVofaTask(void* argument);

void VofaSetMode(int mode);
int VofaGetMode(void);

// 任务内计数器（任务栈只有 2 KB，不能打日志，只能靠这些观测）
uint32_t VofaSentFrames(void);
uint32_t VofaFailedFrames(void);
uint32_t VofaLastResult(void);

#ifdef __cplusplus
}
#endif

#endif //INC_4PI_VOFA_TASK_HPP
