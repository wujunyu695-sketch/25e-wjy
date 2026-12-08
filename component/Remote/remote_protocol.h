#ifndef REMOTE_PROTOCOL_H
#define REMOTE_PROTOCOL_H
#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>
#define REMOTE_LINE_SIZE 320U
#define REMOTE_TRACK_VALUE_COUNT 31U
typedef enum {
    REMOTE_INVALID, REMOTE_PING, REMOTE_STATUS, REMOTE_CONFIG,
    REMOTE_RUN_HOLD, REMOTE_STOP, REMOTE_BLACK, REMOTE_WHITE,
    REMOTE_ZERO, REMOTE_ZERO_CURRENT, REMOTE_TARGET, REMOTE_TURN, REMOTE_TRACK_CONFIG, REMOTE_RUN_TRACK,
    REMOTE_SET_OPERATING_MODE, REMOTE_SET_BASE_SPEED,
    REMOTE_GIMBAL_CONFIG, REMOTE_GIMBAL_TARGET, REMOTE_GIMBAL_RELATIVE,
    REMOTE_GIMBAL_JOG, REMOTE_GIMBAL_STOP, REMOTE_GIMBAL_ZERO,
    REMOTE_GIMBAL_HOME_SET, REMOTE_RESET, REMOTE_TURN_TIME
} Remote_Command_e;
typedef struct {
    uint32_t sequence;
    Remote_Command_e command;
    int32_t values[REMOTE_TRACK_VALUE_COUNT]; // CONFIG使用前8项；TRACK CONFIG3使用31项
} Remote_Request_t;
typedef struct {
    char line[REMOTE_LINE_SIZE];
    uint16_t size;
    bool discard;
} Remote_Parser_t;
typedef void (*Remote_Request_Callback)(const Remote_Request_t *request);
void Remote_Parser_Reset(Remote_Parser_t *parser);
void Remote_Parser_Input(Remote_Parser_t *parser, const uint8_t *data, size_t size,
                         Remote_Request_Callback callback);
#endif
