#ifndef INC_4PI_CMD_QUEUE_HPP
#define INC_4PI_CMD_QUEUE_HPP

#include "cmsis_os2.h"
#include "cmd_types.h"

extern "C" osMessageQueueId_t buzzerQueueHandle;
extern "C" osMessageQueueId_t modeQueueHandle;

namespace cmd
{

// Forward declaration for queue handle mapping
template <typename Cmd>
struct QueueTraits;

// BuzzerCmd -> buzzerQueueHandle mapping
template <>
struct QueueTraits<BuzzerCmd>
{
    static osMessageQueueId_t handle();
};

inline osMessageQueueId_t QueueTraits<BuzzerCmd>::handle()
{
    return ::buzzerQueueHandle;
}

template <>
struct QueueTraits<ModeRequest>
{
    static osMessageQueueId_t handle();
};

inline osMessageQueueId_t QueueTraits<ModeRequest>::handle()
{
    return ::modeQueueHandle;
}

template <typename Cmd>
inline osStatus_t push(const Cmd& cmd, uint8_t prio = 0, uint32_t timeout = 0)
{
    osMessageQueueId_t queue = QueueTraits<Cmd>::handle();
    if (queue == nullptr)
    {
        return osErrorParameter;
    }
    return osMessageQueuePut(queue, &cmd, prio, timeout);
}

template <typename Cmd>
inline osStatus_t get(Cmd& cmd, uint32_t timeout = 0)
{
    osMessageQueueId_t queue = QueueTraits<Cmd>::handle();
    if (queue == nullptr)
    {
        return osErrorParameter;
    }
    return osMessageQueueGet(queue, &cmd, nullptr, timeout);
}

}

#endif //INC_4PI_CMD_QUEUE_HPP
