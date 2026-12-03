#include "jy61p.h"
#include <string.h>

/* 帧格式依据WITMOTION/WitStandardProtocol_JY901的官方标准协议SDK：
 * 55 + 类型 + 8字节数据 + 前10字节累加校验，数据低字节在前。
 * 这里只实现模块测试用的角度与原始加速度/角速度，不向传感器写配置。 */
JY61P_Feedback_t jy61p_feedback;
static uint8_t frame[11], frame_size;

void JY61P_Reset_Parser(void) { frame_size = 0; jy61p_feedback.angle_valid = false; }
void JY61P_Init(void) { memset(&jy61p_feedback, 0, sizeof jy61p_feedback); frame_size = 0; }

static int16_t JY61P_Read_Signed(const uint8_t *data) {
    uint16_t value = (uint16_t)data[0] | (uint16_t)((uint16_t)data[1] << 8);
    return (int16_t)(value < 32768U ? (int32_t)value : (int32_t)value - 65536);
}

void JY61P_Input(const uint8_t *data, size_t size, uint32_t now_ms) {
    if (!data) return;
    for (size_t i = 0; i < size; ++i) {
        frame[frame_size++] = data[i];
        /* 遇到噪声或校验失败时滑动一字节重新找帧头，可处理粘包/分包。 */
        while (frame_size && frame[0] != 0x55) {
            --frame_size;
            memmove(frame, frame + 1, frame_size);
        }
        if (frame_size < sizeof frame) continue;
        uint8_t checksum = 0;
        for (uint8_t j = 0; j < 10; ++j) checksum = (uint8_t)(checksum + frame[j]);
        if (checksum != frame[10]) {
            ++jy61p_feedback.checksum_error_count;
            --frame_size;
            memmove(frame, frame + 1, frame_size);
            continue;
        }
        ++jy61p_feedback.frame_count;
        for (uint8_t axis = 0; axis < 3; ++axis) {
            int16_t value = JY61P_Read_Signed(&frame[2 + axis * 2]);
            if (frame[1] == 0x51) jy61p_feedback.acceleration_raw[axis] = value;
            if (frame[1] == 0x52) jy61p_feedback.angular_velocity_raw[axis] = value;
            if (frame[1] == 0x53) jy61p_feedback.angle_deg[axis] = value * (180.0f / 32768.0f);
        }
        if (frame[1] == 0x53) {
            ++jy61p_feedback.angle_frame_count;
            jy61p_feedback.angle_update_ms = now_ms;
            jy61p_feedback.angle_valid = true;
        }
        frame_size = 0;
    }
}
void JY61P_Check_Timeout(uint32_t now_ms) {
    if (now_ms - jy61p_feedback.angle_update_ms >= JY61P_TIMEOUT_MS) jy61p_feedback.angle_valid = false;
}
