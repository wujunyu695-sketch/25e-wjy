#ifndef JY61P_H
#define JY61P_H
#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>
#define JY61P_TIMEOUT_MS 500U
typedef struct {
    float angle_deg[3];         // X横滚、Y俯仰、Z偏航，单位度
    int16_t acceleration_raw[3], angular_velocity_raw[3];
    uint32_t frame_count, angle_frame_count, checksum_error_count;
    uint32_t angle_update_ms;
    bool angle_valid;
} JY61P_Feedback_t;
extern JY61P_Feedback_t jy61p_feedback;
void JY61P_Init(void);
void JY61P_Reset_Parser(void);
/* 适用于维特标准11字节主动输出协议；不是Modbus解析器。 */
void JY61P_Input(const uint8_t *data, size_t size, uint32_t now_ms);
void JY61P_Check_Timeout(uint32_t now_ms);
#endif
