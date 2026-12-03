#ifndef WHEEL_ENCODER_H
#define WHEEL_ENCODER_H
#include <stdint.h>
/* 16位计数器自然回绕差分。前提：每次采样的真实变化绝对值小于32768。 */
int32_t Wheel_Encoder_Delta(uint16_t current, uint16_t previous);
#endif
