#ifndef GRAYSCALE_H
#define GRAYSCALE_H
#include <stdbool.h>
#include <stdint.h>
#define GRAYSCALE_MIN_CALIBRATION_SPAN 50
#define GRAYSCALE_BLACK_THRESHOLD     333
#define GRAYSCALE_WHITE_THRESHOLD     667

typedef struct {
    uint16_t black[8], white[8];
    uint16_t normalized[8]; // 黑=0、白=1000；仅接受白ADC高于黑ADC的有效校准
    uint8_t black_mask;     // bit0对应CH1；1表示检测到黑色
    uint32_t frame_count;
    bool calibrated;
    bool valid;
} Grayscale_t;
extern Grayscale_t grayscale;
void Grayscale_Init(void);
bool Grayscale_Set_Calibration(const uint16_t black[8], const uint16_t white[8]);
void Grayscale_Update(const uint16_t raw[8], uint32_t frame_count);
#endif
