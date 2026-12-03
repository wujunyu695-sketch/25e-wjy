#ifndef BSP_BLUETOOTH_UART_H
#define BSP_BLUETOOTH_UART_H
#include "stm32f4xx_hal.h"
#include <stddef.h>
#include <stdbool.h>
#define BLUETOOTH_UART_DMA_SIZE 128U
#define BLUETOOTH_UART_FIFO_SIZE 512U
typedef struct {
    uint32_t received_bytes, rx_events, error_count, overflow_count, restart_count;
    uint32_t last_error;
    uint16_t last_rx_size;
    uint8_t last_rx[BLUETOOTH_UART_DMA_SIZE];
} Bluetooth_UART_Debug_t;
extern volatile Bluetooth_UART_Debug_t bluetooth_uart_debug;
HAL_StatusTypeDef BSP_BluetoothUART_Init(void); // UART5：无线串口
void BSP_BluetoothUART_Task(void);
size_t BSP_BluetoothUART_Read(uint8_t *data, size_t capacity);
void BSP_BluetoothUART_RxEvent(UART_HandleTypeDef *uart, uint16_t position);
void BSP_BluetoothUART_Error(UART_HandleTypeDef *uart);
HAL_StatusTypeDef BSP_BluetoothUART_Send(const uint8_t *data, uint16_t size);
bool BSP_BluetoothUART_TxIdle(void);
#endif
