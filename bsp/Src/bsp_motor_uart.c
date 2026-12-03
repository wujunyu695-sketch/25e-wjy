// Emm V5双轴串口：yaw用USART1 PB6/PB7，pitch用USART2 PD5/PD6，115200、8N1。


/*********************************************************************************************************
 *                                              函数实现
 *********************************************************************************************************/
/*********************************************************************************************************
 *                                              包含头文件
 *********************************************************************************************************/
#include "bsp_motor_uart.h"
#include "usart.h"
#include <string.h>
#define MOTOR_UART_DMA_SIZE 128U
#define MOTOR_UART_FIFO_SIZE 512U
typedef struct {
    UART_HandleTypeDef *uart;
    uint8_t dma_buffer[MOTOR_UART_DMA_SIZE], fifo[MOTOR_UART_FIFO_SIZE];
    uint16_t dma_position;
    volatile uint16_t write_position, read_position;
    volatile uint8_t restart_pending;
    volatile uint32_t stream_epoch;
} Motor_UART_Channel_t;
static Motor_UART_Channel_t uart_channels[2];
volatile uint32_t motor_uart_overflow_count, motor_uart_error_count;
volatile Motor_UART_Debug_t motor_uart_debug, pitch_uart_debug;
/* 每个函数使用局部channel指针，中断切换不会改变主循环所用的通道。 */

HAL_StatusTypeDef BSP_MotorUART_Bind(uint8_t index, UART_HandleTypeDef *uart) {
    if (index >= 2 || !uart || !uart->hdmarx || uart->hdmarx->Init.Mode != DMA_CIRCULAR)
        return HAL_ERROR;
    if (uart_channels[1U - index].uart == uart)
        return HAL_ERROR;
    if (uart_channels[index].uart)
        return HAL_BUSY;
    uart_channels[index].uart = uart;
    return HAL_OK;
}
/**
 * @brief 启动指定串口循环DMA接收，保留半满、全满和空闲事件。
 */
HAL_StatusTypeDef BSP_MotorUART_Init_Channel(uint8_t index) {
    if (index >= 2 || !uart_channels[index].uart) return HAL_ERROR;
    Motor_UART_Channel_t *channel = &uart_channels[index];
    channel->dma_position = 0;
    channel->write_position = 0;
    channel->read_position = 0;
    channel->restart_pending = 0;
    return HAL_UARTEx_ReceiveToIdle_DMA(channel->uart, channel->dma_buffer, MOTOR_UART_DMA_SIZE);
}
/**
 * @brief 阻塞发送短报文，并记录最近一次发送数据。
 */
HAL_StatusTypeDef BSP_MotorUART_Send_Channel(uint8_t index, const uint8_t *data_buffer, uint16_t data_size) {
    if (index >= 2 || !uart_channels[index].uart) return HAL_ERROR;
    Motor_UART_Channel_t *channel = &uart_channels[index];
    volatile Motor_UART_Debug_t *debug = index ? &pitch_uart_debug : &motor_uart_debug;
    if (channel->restart_pending) return HAL_BUSY;
    debug->last_tx_size = data_size;
    for (uint16_t byte_index = 0; byte_index < data_size && byte_index < 32; ++byte_index)
        debug->last_tx[byte_index] = data_buffer[byte_index];
    HAL_StatusTypeDef result = HAL_UART_Transmit(channel->uart, (uint8_t *)data_buffer, data_size, 30);
    debug->last_tx_result = result;
    if (result == HAL_OK) {
        ++debug->tx_frames;
        debug->tx_bytes += data_size;
    }
    return result;
}

/**
 * @brief 将DMA新增字节复制到FIFO；中断内不解析协议。
 */
void BSP_MotorUART_RxEvent(UART_HandleTypeDef *uart_handle, uint16_t data_size) {
    uint8_t index = uart_handle == uart_channels[0].uart ? 0 : 1;
    Motor_UART_Channel_t *channel = &uart_channels[index];
    if (uart_handle != channel->uart || data_size > MOTOR_UART_DMA_SIZE || channel->restart_pending) return;
    volatile Motor_UART_Debug_t *debug = index ? &pitch_uart_debug : &motor_uart_debug;
    //debug的变量
    ++debug->rx_events;
    debug->last_rx_size = data_size;
    //复制数组
    //debug数组
    for (uint16_t byte_index = 0; byte_index < data_size; ++byte_index)
        debug->last_rx[byte_index] = channel->dma_buffer[byte_index];

    /* 回调Size是旧事件位置，HT/TC与IDLE可能乱序。
     * 使用当前NDTR，迟到事件不再重复搬运旧数据。保持HT开启以避免整圈覆盖。 */
    uint16_t remaining = (uint16_t)__HAL_DMA_GET_COUNTER(uart_handle->hdmarx);
    if (remaining > MOTOR_UART_DMA_SIZE) return;
    uint16_t write_position = (MOTOR_UART_DMA_SIZE - remaining) % MOTOR_UART_DMA_SIZE;
    while (channel->dma_position != write_position) {
        uint16_t next_write_position = (uint16_t)((channel->write_position + 1U) % MOTOR_UART_FIFO_SIZE);

        if (next_write_position != channel->read_position) {
            // 将DMA新增字节写入FIFO
            channel->fifo[channel->write_position] = channel->dma_buffer[channel->dma_position];
            __DMB();
            channel->write_position = next_write_position;
        } else {
            ++motor_uart_overflow_count;
            ++debug->overflow_count;
            ++channel->stream_epoch;
            channel->restart_pending = 1;
            break; // 丢字节后整条接收流失效，主循环统一恢复
        }
        channel->dma_position = (channel->dma_position + 1U) % MOTOR_UART_DMA_SIZE;
        ++debug->rx_bytes;
    }
}
/**
 * @brief 从中断写入的FIFO取出字节，仅在主循环调用。
 */
size_t BSP_MotorUART_Read_Channel(uint8_t index, uint8_t *data_buffer, size_t capacity) {
    if (index >= 2) return 0;
    Motor_UART_Channel_t *channel = &uart_channels[index];
    if (channel->restart_pending) return 0;
    size_t data_length = 0;
    while (data_length < capacity && channel->read_position != channel->write_position) {
        data_buffer[data_length++] = channel->fifo[channel->read_position];
        __DMB();
        channel->read_position = (uint16_t)((channel->read_position + 1U) % MOTOR_UART_FIFO_SIZE);
    }
    return data_length;
}
/**
 * @brief 记录UART硬件错误，交由主循环恢复。
 */
void BSP_MotorUART_Error(UART_HandleTypeDef *uart_handle) {
    for (uint8_t index = 0; index < 2; ++index) {
        Motor_UART_Channel_t *channel = &uart_channels[index];
        if (uart_handle == channel->uart) {
            ++motor_uart_error_count;
            volatile Motor_UART_Debug_t *debug = index ? &pitch_uart_debug : &motor_uart_debug;
            debug->last_uart_error = uart_handle->ErrorCode;
            ++debug->error_count;
            debug->error_time_ms = HAL_GetTick();
            if (uart_handle->ErrorCode & HAL_UART_ERROR_FE) ++debug->framing_errors;
            if (uart_handle->ErrorCode & HAL_UART_ERROR_NE) ++debug->noise_errors;
            if (uart_handle->ErrorCode & HAL_UART_ERROR_ORE) ++debug->overrun_errors;
            ++channel->stream_epoch;
            channel->restart_pending = 1;
        }
    }
}
/** @brief 两路串口错误恢复，不在中断中执行阻塞中止。 */
void BSP_MotorUART_Task(void) {
    for (uint8_t index = 0; index < 2; ++index) {
        Motor_UART_Channel_t *channel = &uart_channels[index];
        if (!channel->restart_pending) continue;
        volatile Motor_UART_Debug_t *debug = index ? &pitch_uart_debug : &motor_uart_debug;
        debug->last_restart_result = HAL_UART_AbortReceive(channel->uart);
        if (debug->last_restart_result != HAL_OK) continue;
        /* DMA已停止；先消费旧恢复请求，再启动接收。
         * 启动期间的新错误仍可重新置位，绝不在启动后清标志。 */
        uint32_t mask = __get_PRIMASK();
        __disable_irq();
        channel->dma_position = 0;
        channel->read_position = channel->write_position = 0;
        channel->restart_pending = 0;
        __set_PRIMASK(mask);
        debug->last_restart_result = HAL_UARTEx_ReceiveToIdle_DMA(
            channel->uart, channel->dma_buffer, MOTOR_UART_DMA_SIZE);
        if (debug->last_restart_result != HAL_OK) channel->restart_pending = 1;
        else ++debug->restart_count;
    }
}
/* 保留原来的单电机接口，默认通道0。 */
HAL_StatusTypeDef BSP_MotorUART_Init(void) {
    if (!uart_channels[0].uart) BSP_MotorUART_Bind(0, &huart1);
    return BSP_MotorUART_Init_Channel(0);
}
HAL_StatusTypeDef BSP_MotorUART_Send(const uint8_t *data, uint16_t size) {
    return BSP_MotorUART_Send_Channel(0, data, size);
}
size_t BSP_MotorUART_Read(uint8_t *data, size_t size) {
    return BSP_MotorUART_Read_Channel(0, data, size);
}

/* 单调代数通知协议层：错误后旧半包和旧请求不得继续使用。 */
uint32_t BSP_MotorUART_Stream_Epoch(uint8_t index) {
    return index < 2 ? uart_channels[index].stream_epoch : 0;
}
