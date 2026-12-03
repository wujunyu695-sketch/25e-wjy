#ifndef BSP_GRAYSCALE_H
#define BSP_GRAYSCALE_H
#include <stdbool.h>
#include <stdint.h>

#define GRAYSCALE_CHANNEL_COUNT       8U
#define GRAYSCALE_AVERAGE_COUNT       8U
#define GRAYSCALE_MUX_SETTLE_MS       1U  // 初始保守等待值，非手册保证的MUX稳定时间
#define GRAYSCALE_CONVERSION_TIMEOUT_MS 5U

typedef struct {
    uint16_t raw[GRAYSCALE_CHANNEL_COUNT]; // CH1~CH8，ADC原始值0~4095
    uint32_t frame_count;
    uint32_t update_time_ms;
    uint32_t error_count;
    bool valid;
} Grayscale_Raw_t;
extern Grayscale_Raw_t grayscale_raw;
void BSP_Grayscale_Init(void);
void BSP_Grayscale_Task(void); // 非阻塞：每次只推进一个采样步骤
#endif
