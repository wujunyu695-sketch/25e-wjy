#include "grayscale.h"
#include <string.h>
Grayscale_t grayscale;

void Grayscale_Init(void) { memset(&grayscale, 0, sizeof grayscale); }

bool Grayscale_Set_Calibration(const uint16_t black[8], const uint16_t white[8]) {
    /* 此型号正常白大黑小；禁止把异常极性自动解释成有效校准。 */
    grayscale.calibrated = grayscale.valid = false;
    grayscale.black_mask = 0;
    if (!black || !white) return false;
    for (uint8_t i = 0; i < 8; ++i) {
        int32_t span = (int32_t)white[i] - black[i];
        if (black[i] > 4095 || white[i] > 4095 ||
            span < GRAYSCALE_MIN_CALIBRATION_SPAN) return false;
    }
    memcpy(grayscale.black, black, sizeof grayscale.black);
    memcpy(grayscale.white, white, sizeof grayscale.white);
    grayscale.calibrated = true;
    grayscale.valid = false;
    grayscale.black_mask = 0;
    return true;
}

void Grayscale_Update(const uint16_t raw[8], uint32_t frame_count) {
    if (!raw || !grayscale.calibrated) { grayscale.valid = false; return; }
    for (uint8_t i = 0; i < 8; ++i) {
        int32_t value = ((int32_t)raw[i] - grayscale.black[i]) * 1000 /
                        ((int32_t)grayscale.white[i] - grayscale.black[i]);
        if (value < 0) value = 0;
        if (value > 1000) value = 1000;
        grayscale.normalized[i] = (uint16_t)value;
        /* 首帧用中点判定；以后采用滞回，抑制边缘抖动。 */
        if (!grayscale.valid) {
            if (value < 500) grayscale.black_mask |= (uint8_t)(1U << i);
            else grayscale.black_mask &= (uint8_t)~(1U << i);
        } else if (value < GRAYSCALE_BLACK_THRESHOLD) grayscale.black_mask |= (uint8_t)(1U << i);
        else if (value > GRAYSCALE_WHITE_THRESHOLD) grayscale.black_mask &= (uint8_t)~(1U << i);
    }
    grayscale.frame_count = frame_count;
    grayscale.valid = true;
}
