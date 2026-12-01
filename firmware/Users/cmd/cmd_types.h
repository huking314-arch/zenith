#ifndef INC_4PI_CMD_TYPES_H
#define INC_4PI_CMD_TYPES_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct
{
    uint16_t tone : 3; // 1~7
    uint16_t times : 4; // count
    uint16_t duration : 9; // ms
} BuzzerCmd;

typedef enum
{
    MODE_REQ_PC = 0,
    MODE_REQ_HOME = 1,
    MODE_REQ_DAMP = 2,
    MODE_REQ_DRAG = 3,
    MODE_REQ_POWEROFF = 4,
    MODE_REQ_ESTOP = 5,
} ModeRequestType;

typedef enum
{
    MODE_PRIO_LOW = 0,
    MODE_PRIO_NORMAL = 1,
    MODE_PRIO_HIGH = 2,
    MODE_PRIO_CRITICAL = 3,
} ModeRequestPriority;

typedef struct
{
    uint8_t type;      // ModeRequestType
    uint8_t priority;  // ModeRequestPriority
    uint16_t flags;    // reserved for future use
} ModeRequest;

#ifdef __cplusplus
}
#endif

#endif //INC_4PI_CMD_TYPES_H
