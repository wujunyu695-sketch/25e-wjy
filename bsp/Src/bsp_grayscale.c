#include "bsp_grayscale.h"
#include "adc.h"
#include "main.h"
#include <string.h>

Grayscale_Raw_t grayscale_raw;
static uint16_t pending_frame[GRAYSCALE_CHANNEL_COUNT];
static uint8_t selected_channel, sample_count;
static uint32_t sample_sum, state_time_ms;
static bool waiting_conversion, discarded_first;

static void Grayscale_Select(uint8_t channel) {
    /* AD0是最低位；000选CH1，111选CH8。只修改PC1/2/3。 */
    uint32_t set_pins = (uint32_t)(channel & 7U) << 1;
    GPIOC->BSRR = ((uint32_t)(GRAY_AD0_Pin | GRAY_AD1_Pin | GRAY_AD2_Pin) & ~set_pins) << 16 | set_pins;
    state_time_ms = HAL_GetTick();
    waiting_conversion = false;
    discarded_first = false;
    sample_count = 0;
    sample_sum = 0;
}

void BSP_Grayscale_Init(void) {
    memset(&grayscale_raw, 0, sizeof grayscale_raw);
    selected_channel = 0;
    Grayscale_Select(selected_channel);
}

static void Grayscale_Recover(void) {
    HAL_ADC_Stop(&hadc1);
    ++grayscale_raw.error_count;
    grayscale_raw.valid = false;
    selected_channel = 0; // 放弃不完整帧；完整8路采完才发布
    Grayscale_Select(selected_channel);
}

void BSP_Grayscale_Task(void) {
    uint32_t now = HAL_GetTick();
    if (!waiting_conversion) {
        if (now - state_time_ms < GRAYSCALE_MUX_SETTLE_MS) return;
        if (HAL_ADC_Start(&hadc1) != HAL_OK) { Grayscale_Recover(); return; }
        waiting_conversion = true;
        state_time_ms = now;
        return;
    }
    HAL_StatusTypeDef status = HAL_ADC_PollForConversion(&hadc1, 0);
    if (status == HAL_TIMEOUT && now - state_time_ms < GRAYSCALE_CONVERSION_TIMEOUT_MS) return;
    if (status != HAL_OK) { Grayscale_Recover(); return; }
    uint16_t value = (uint16_t)HAL_ADC_GetValue(&hadc1);
    HAL_ADC_Stop(&hadc1);
    if (!discarded_first) discarded_first = true; // 切通道后丢弃第一次，减少前一通道残留
    else { sample_sum += value; ++sample_count; }
    if (sample_count < GRAYSCALE_AVERAGE_COUNT) {
        if (HAL_ADC_Start(&hadc1) != HAL_OK) { Grayscale_Recover(); return; }
        state_time_ms = now;
        return;
    }
    pending_frame[selected_channel] = (uint16_t)(sample_sum / GRAYSCALE_AVERAGE_COUNT);
    if (++selected_channel == GRAYSCALE_CHANNEL_COUNT) {
        memcpy(grayscale_raw.raw, pending_frame, sizeof pending_frame);
        ++grayscale_raw.frame_count;
        grayscale_raw.update_time_ms = now;
        grayscale_raw.valid = true;
        selected_channel = 0;
    }
    Grayscale_Select(selected_channel);
}
