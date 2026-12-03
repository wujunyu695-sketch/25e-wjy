// Emm V5双轴串口：yaw用USART1 PB6/PB7，pitch用USART2 PD5/PD6，115200、8N1。
#ifndef BSP_MOTOR_UART_H
#define BSP_MOTOR_UART_H
// 包含头文件

/*********************************************************************************************************
 *                                              包含头文件
 *********************************************************************************************************/
#include "stm32f4xx_hal.h"
#include <stddef.h>
HAL_StatusTypeDef BSP_MotorUART_Init(void);
HAL_StatusTypeDef BSP_MotorUART_Send(const uint8_t *data_buffer, uint16_t data_size);
size_t BSP_MotorUART_Read(uint8_t *data_buffer, size_t capacity);
void BSP_MotorUART_Task(void);
uint32_t BSP_MotorUART_Stream_Epoch(uint8_t index);
extern volatile uint32_t motor_uart_overflow_count;
extern volatile uint32_t motor_uart_error_count;

/*********************************************************************************************************
 *                                              枚举与结构体定义
 *********************************************************************************************************/
typedef struct {
    uint32_t tx_frames;
    uint32_t tx_bytes;
    uint32_t rx_bytes;
    uint32_t rx_events;
    uint32_t last_uart_error;
    uint32_t error_count, error_time_ms, restart_count, overflow_count;
    uint32_t framing_errors, noise_errors, overrun_errors;
    HAL_StatusTypeDef last_restart_result;
    uint16_t last_tx_size, last_rx_size;
    uint8_t last_tx[32], last_rx[128];
    HAL_StatusTypeDef last_tx_result;
} Motor_UART_Debug_t;
extern volatile Motor_UART_Debug_t motor_uart_debug;
/* 通道0=yaw，通道1=pitch；第二路必须先在Cube中配置循环RX DMA。 */
HAL_StatusTypeDef BSP_MotorUART_Bind(uint8_t index, UART_HandleTypeDef *uart);
HAL_StatusTypeDef BSP_MotorUART_Init_Channel(uint8_t index);
HAL_StatusTypeDef BSP_MotorUART_Send_Channel(uint8_t index, const uint8_t *data, uint16_t size);
size_t BSP_MotorUART_Read_Channel(uint8_t index, uint8_t *data, size_t size);
extern volatile Motor_UART_Debug_t pitch_uart_debug;
/* 由统一HAL回调分发，避免多个模块重复定义同名HAL回调。 */
void BSP_MotorUART_RxEvent(UART_HandleTypeDef *uart_handle, uint16_t data_size);
void BSP_MotorUART_Error(UART_HandleTypeDef *uart_handle);
#endif
