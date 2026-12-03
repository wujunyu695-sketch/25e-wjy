#include "bsp_motor_uart.h"
#include "bsp_sensor_uart.h"
#include "bsp_bluetooth_uart.h"

/* HAL回调全工程只保留一份，按串口句柄分发；中断中只搬运字节。 */
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *uart, uint16_t position) {
    BSP_MotorUART_RxEvent(uart, position);
    BSP_SensorUART_RxEvent(uart, position);
    BSP_BluetoothUART_RxEvent(uart, position);
}
void HAL_UART_ErrorCallback(UART_HandleTypeDef *uart) {
    BSP_MotorUART_Error(uart);
    BSP_SensorUART_Error(uart);
    BSP_BluetoothUART_Error(uart);
}
