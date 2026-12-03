#ifndef REMOTE_CONTROL_H
#define REMOTE_CONTROL_H
#include <stdint.h>
#include <stdbool.h>
#define REMOTE_HEARTBEAT_TIMEOUT_MS 1500U
#define REMOTE_TELEMETRY_PERIOD_MS 100U
typedef enum { REMOTE_OPERATING_DEBUG = 0, REMOTE_OPERATING_APPLICATION = 1 } Remote_Operating_Mode_e;
typedef struct {
    bool ready, running, link_timeout;
    Remote_Operating_Mode_e operating_mode;
    uint32_t last_ping_ms, last_sequence, rejected_count, tx_errors;
} Remote_Control_t;
extern Remote_Control_t remote_control;
void Remote_Control_Init(void);
void Remote_Control_Task(void);
#endif
