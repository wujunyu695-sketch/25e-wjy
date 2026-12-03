#ifndef BSP_SENSOR_UART_H
#define BSP_SENSOR_UART_H
#include "stm32f4xx_hal.h"
#include <stddef.h>
#define SENSOR_UART_DMA_SIZE 128U
#define SENSOR_UART_FIFO_SIZE 512U
typedef struct {
    uint32_t received_bytes, rx_events, error_count, overflow_count, restart_count;
    uint32_t last_error;
    uint16_t last_rx_size;
    uint8_t last_rx[SENSOR_UART_DMA_SIZE];
} Sensor_UART_Debug_t;
extern volatile Sensor_UART_Debug_t sensor_uart_debug;
HAL_StatusTypeDef BSP_SensorUART_Init(void); // USART3：JY61P
void BSP_SensorUART_Task(void);
size_t BSP_SensorUART_Read(uint8_t *data, size_t capacity);
void BSP_SensorUART_RxEvent(UART_HandleTypeDef *uart, uint16_t position);
void BSP_SensorUART_Error(UART_HandleTypeDef *uart);
#endif
