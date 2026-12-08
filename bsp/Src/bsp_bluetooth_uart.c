#include "bsp_bluetooth_uart.h"
#include "usart.h"
#include <string.h>

volatile Bluetooth_UART_Debug_t bluetooth_uart_debug;
static uint8_t dma_buffer[BLUETOOTH_UART_DMA_SIZE], receive_fifo[BLUETOOTH_UART_FIFO_SIZE];
static uint16_t dma_read_position;
static volatile uint16_t fifo_write_position, fifo_read_position;
static volatile uint8_t restart_pending;

HAL_StatusTypeDef BSP_BluetoothUART_Init(void) {
    dma_read_position = fifo_write_position = fifo_read_position = 0;
    restart_pending = 0;
    if (!huart5.hdmarx || huart5.hdmarx->Init.Mode != DMA_CIRCULAR) return HAL_ERROR;
    return HAL_UARTEx_ReceiveToIdle_DMA(&huart5, dma_buffer, sizeof dma_buffer);
}

void BSP_BluetoothUART_RxEvent(UART_HandleTypeDef *uart, uint16_t position) {
    if (uart != &huart5 || restart_pending || position > BLUETOOTH_UART_DMA_SIZE) return;
    ++bluetooth_uart_debug.rx_events;
    bluetooth_uart_debug.last_rx_size = position;
    for (uint16_t i = 0; i < position; ++i) bluetooth_uart_debug.last_rx[i] = dma_buffer[i];
    /* 事件位置可能迟到：以实时DMA写指针消费新增字节，避免TC重复搬运。 */
    uint16_t remaining = (uint16_t)__HAL_DMA_GET_COUNTER(uart->hdmarx);
    if (remaining > BLUETOOTH_UART_DMA_SIZE) return;
    uint16_t write_position = (BLUETOOTH_UART_DMA_SIZE - remaining) % BLUETOOTH_UART_DMA_SIZE;
    while (dma_read_position != write_position) {
        uint16_t next = (uint16_t)((fifo_write_position + 1U) % BLUETOOTH_UART_FIFO_SIZE);
        if (next != fifo_read_position) {
            receive_fifo[fifo_write_position] = dma_buffer[dma_read_position];
            __DMB();
            fifo_write_position = next;
        } else {
            ++bluetooth_uart_debug.overflow_count;
            restart_pending = 1;
            break;
        }
        dma_read_position = (dma_read_position + 1U) % BLUETOOTH_UART_DMA_SIZE;
        ++bluetooth_uart_debug.received_bytes;
    }
}

size_t BSP_BluetoothUART_Read(uint8_t *data, size_t capacity) {
    if (!data || restart_pending) return 0;
    size_t size = 0;
    while (size < capacity && fifo_read_position != fifo_write_position) {
        __DMB();
        data[size++] = receive_fifo[fifo_read_position];
        __DMB();
        fifo_read_position = (uint16_t)((fifo_read_position + 1U) % BLUETOOTH_UART_FIFO_SIZE);
    }
    return size;
}

void BSP_BluetoothUART_Error(UART_HandleTypeDef *uart) {
    if (uart != &huart5) return;
    ++bluetooth_uart_debug.error_count;
    bluetooth_uart_debug.last_error = uart->ErrorCode;
    restart_pending = 1;
}

void BSP_BluetoothUART_Task(void) {
    if (!restart_pending) return;
    if (HAL_UART_AbortReceive(&huart5) != HAL_OK) return;
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    dma_read_position = 0;
    fifo_read_position = fifo_write_position = 0;
    restart_pending = 0;
    __set_PRIMASK(mask);
    /* 先消费旧错误；启动时的新错误不得被清零覆盖，HAL调用不放在关中断区。 */
    if (HAL_UARTEx_ReceiveToIdle_DMA(&huart5, dma_buffer, sizeof dma_buffer) == HAL_OK)
        ++bluetooth_uart_debug.restart_count;
    else restart_pending = 1;
}

/* 发送缓冲区必须在中断发送完成前保持有效；主循环单一生产者。 */
HAL_StatusTypeDef BSP_BluetoothUART_Send(const uint8_t *data, uint16_t size) {
    static uint8_t transmit_buffer[1024];
    if (!data || size == 0 || size > sizeof transmit_buffer) return HAL_ERROR;
    if (huart5.gState != HAL_UART_STATE_READY) return HAL_BUSY;
    memcpy(transmit_buffer, data, size);
    return HAL_UART_Transmit_IT(&huart5, transmit_buffer, size);
}
bool BSP_BluetoothUART_TxIdle(void) { return huart5.gState == HAL_UART_STATE_READY; }
