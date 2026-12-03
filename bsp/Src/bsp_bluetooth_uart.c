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
    /* DMA与UART中断同抢占优先级，避免两个生产者回调彼此打断。 */
    /* 末尾N之后的HT属于新一轮，必须允许N->0->N/2；只有本轮落后的HT才跳过。 */
    if (HAL_UARTEx_GetRxEventType(uart) == HAL_UART_RXEVENT_HT &&
        dma_read_position != BLUETOOTH_UART_DMA_SIZE && dma_read_position >= position) return;
    while (dma_read_position != position) {
        if (dma_read_position == BLUETOOTH_UART_DMA_SIZE) dma_read_position = 0;
        if (dma_read_position == position) break;
        uint16_t next = (uint16_t)((fifo_write_position + 1U) % BLUETOOTH_UART_FIFO_SIZE);
        if (next != fifo_read_position) {
            receive_fifo[fifo_write_position] = dma_buffer[dma_read_position];
            __DMB();
            fifo_write_position = next;
        } else ++bluetooth_uart_debug.overflow_count;
        ++dma_read_position;
        ++bluetooth_uart_debug.received_bytes;
    }
}

size_t BSP_BluetoothUART_Read(uint8_t *data, size_t capacity) {
    if (!data) return 0;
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
    dma_read_position = 0;
    fifo_read_position = fifo_write_position = 0;
    /* 启动接收与清错误标志作为一次原子操作，避免覆盖刚发生的新错误。 */
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    if (HAL_UARTEx_ReceiveToIdle_DMA(&huart5, dma_buffer, sizeof dma_buffer) == HAL_OK) {
        restart_pending = 0;
        ++bluetooth_uart_debug.restart_count;
    }
    __set_PRIMASK(mask);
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
