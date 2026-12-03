#include "bsp_sensor_uart.h"
#include "usart.h"

volatile Sensor_UART_Debug_t sensor_uart_debug;
static uint8_t dma_buffer[SENSOR_UART_DMA_SIZE], receive_fifo[SENSOR_UART_FIFO_SIZE];
static uint16_t dma_read_position;
static volatile uint16_t fifo_write_position, fifo_read_position;
static volatile uint8_t restart_pending;

HAL_StatusTypeDef BSP_SensorUART_Init(void) {
    dma_read_position = fifo_write_position = fifo_read_position = 0;
    restart_pending = 0;
    if (!huart3.hdmarx || huart3.hdmarx->Init.Mode != DMA_CIRCULAR) return HAL_ERROR;
    return HAL_UARTEx_ReceiveToIdle_DMA(&huart3, dma_buffer, sizeof dma_buffer);
}

void BSP_SensorUART_RxEvent(UART_HandleTypeDef *uart, uint16_t position) {
    if (uart != &huart3 || restart_pending || position > SENSOR_UART_DMA_SIZE) return;
    ++sensor_uart_debug.rx_events;
    sensor_uart_debug.last_rx_size = position;
    for (uint16_t i = 0; i < position; ++i) sensor_uart_debug.last_rx[i] = dma_buffer[i];
    /* DMA与UART中断同抢占优先级，避免两个生产者回调彼此打断。 */
    /* 末尾N之后的HT属于新一轮，必须允许N->0->N/2；只有本轮落后的HT才跳过。 */
    if (HAL_UARTEx_GetRxEventType(uart) == HAL_UART_RXEVENT_HT &&
        dma_read_position != SENSOR_UART_DMA_SIZE && dma_read_position >= position) return;
    while (dma_read_position != position) {
        if (dma_read_position == SENSOR_UART_DMA_SIZE) dma_read_position = 0;
        if (dma_read_position == position) break;
        uint16_t next = (uint16_t)((fifo_write_position + 1U) % SENSOR_UART_FIFO_SIZE);
        if (next != fifo_read_position) {
            receive_fifo[fifo_write_position] = dma_buffer[dma_read_position];
            __DMB();
            fifo_write_position = next;
        } else ++sensor_uart_debug.overflow_count;
        ++dma_read_position;
        ++sensor_uart_debug.received_bytes;
    }
}

size_t BSP_SensorUART_Read(uint8_t *data, size_t capacity) {
    if (!data) return 0;
    size_t size = 0;
    while (size < capacity && fifo_read_position != fifo_write_position) {
        __DMB();
        data[size++] = receive_fifo[fifo_read_position];
        __DMB();
        fifo_read_position = (uint16_t)((fifo_read_position + 1U) % SENSOR_UART_FIFO_SIZE);
    }
    return size;
}

void BSP_SensorUART_Error(UART_HandleTypeDef *uart) {
    if (uart != &huart3) return;
    ++sensor_uart_debug.error_count;
    sensor_uart_debug.last_error = uart->ErrorCode;
    restart_pending = 1;
}

void BSP_SensorUART_Task(void) {
    if (!restart_pending) return;
    if (HAL_UART_AbortReceive(&huart3) != HAL_OK) return;
    dma_read_position = 0;
    fifo_read_position = fifo_write_position = 0;
    /* 启动接收与清错误标志作为一次原子操作，避免覆盖刚发生的新错误。 */
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    if (HAL_UARTEx_ReceiveToIdle_DMA(&huart3, dma_buffer, sizeof dma_buffer) == HAL_OK) {
        restart_pending = 0;
        ++sensor_uart_debug.restart_count;
    }
    __set_PRIMASK(mask);
}
