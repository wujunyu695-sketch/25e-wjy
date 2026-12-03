#include "wheel_encoder.h"
int32_t Wheel_Encoder_Delta(uint16_t current, uint16_t previous) {
    int32_t difference = (int32_t)current - (int32_t)previous;
    if (difference > 32767) difference -= 65536;
    if (difference < -32768) difference += 65536;
    return difference;
}
