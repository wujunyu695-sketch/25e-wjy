#include "stm32f4xx_hal.h"
HAL_StatusTypeDef BSP_MotorUART_Init(void);
HAL_StatusTypeDef BSP_MotorUART_Bind(uint8_t index, UART_HandleTypeDef *uart);
HAL_StatusTypeDef BSP_MotorUART_Init_Channel(uint8_t index);
HAL_StatusTypeDef BSP_MotorUART_Send_Channel(uint8_t index, const uint8_t *data, uint16_t size);
size_t BSP_MotorUART_Read_Channel(uint8_t index, uint8_t *data, size_t size);
void BSP_MotorUART_Task(void);

uint32_t BSP_MotorUART_Stream_Epoch(uint8_t index);
