#ifndef MODULE_TEST_HAL_H
#define MODULE_TEST_HAL_H
#include <stdint.h>
#include <stddef.h>
typedef enum { HAL_OK, HAL_ERROR, HAL_BUSY, HAL_TIMEOUT } HAL_StatusTypeDef;
typedef struct { struct { uint32_t Mode; } Init; uint32_t remaining; } DMA_HandleTypeDef;
typedef struct { DMA_HandleTypeDef *hdmarx; uint32_t ErrorCode, gState; } UART_HandleTypeDef;
typedef struct { uint32_t counter, autoreload, compare[4]; } TIM_HandleTypeDef;
typedef struct { int unused; } ADC_HandleTypeDef;
typedef struct { uint32_t BSRR, ODR; } GPIO_TypeDef;
typedef enum { GPIO_PIN_RESET, GPIO_PIN_SET } GPIO_PinState;
extern GPIO_TypeDef mock_gpio_c, mock_gpio_e;
#define GPIOC (&mock_gpio_c)
#define GPIOE (&mock_gpio_e)
#define __HAL_DMA_GET_COUNTER(h) ((h)->remaining)
#define HAL_UART_STATE_READY 0U
HAL_StatusTypeDef HAL_UART_Transmit_IT(UART_HandleTypeDef *,const uint8_t *,uint16_t);
#define DMA_CIRCULAR 1U
#define HAL_UART_ERROR_FE 4U
#define HAL_UART_ERROR_NE 2U
#define HAL_UART_ERROR_ORE 8U
#define HAL_UART_RXEVENT_HT 1U
#define HAL_UART_RXEVENT_TC 2U
#define HAL_UART_RXEVENT_IDLE 3U
#define TIM_CHANNEL_1 0U
#define TIM_CHANNEL_2 1U
#define TIM_CHANNEL_3 2U
#define TIM_CHANNEL_4 3U
#define TIM_CHANNEL_ALL 15U
#define TIM_FLAG_UPDATE 1U
#define __DMB() ((void)0)
#define __get_PRIMASK() 0U
#define __disable_irq() ((void)0)
#define __set_PRIMASK(x) ((void)(x))
#define __HAL_TIM_SET_COMPARE(h,c,v) ((h)->compare[c]=(v))
#define __HAL_TIM_GET_AUTORELOAD(h) ((h)->autoreload)
#define __HAL_TIM_SET_COUNTER(h,v) ((h)->counter=(v))
#define __HAL_TIM_GET_COUNTER(h) ((h)->counter)
#define __HAL_TIM_DISABLE_OCxPRELOAD(h,c) ((void)(h),(void)(c))
#define __HAL_TIM_CLEAR_FLAG(h,f) ((void)(h),(void)(f))
#define __HAL_DBGMCU_FREEZE_TIM3() ((void)0)
#define __HAL_DBGMCU_FREEZE_TIM4() ((void)0)
#define __HAL_DBGMCU_FREEZE_TIM6() ((void)0)
uint32_t HAL_GetTick(void);
void HAL_GPIO_WritePin(GPIO_TypeDef *,uint16_t,GPIO_PinState);
HAL_StatusTypeDef HAL_TIM_Encoder_Start(TIM_HandleTypeDef *,uint32_t);
HAL_StatusTypeDef HAL_TIM_PWM_Start(TIM_HandleTypeDef *,uint32_t);
HAL_StatusTypeDef HAL_TIM_Base_Start_IT(TIM_HandleTypeDef *);
HAL_StatusTypeDef HAL_UARTEx_ReceiveToIdle_DMA(UART_HandleTypeDef *,uint8_t *,uint16_t);
uint32_t HAL_UARTEx_GetRxEventType(UART_HandleTypeDef *);
HAL_StatusTypeDef HAL_UART_AbortReceive(UART_HandleTypeDef *);
HAL_StatusTypeDef HAL_UART_Transmit(UART_HandleTypeDef *,uint8_t *,uint16_t,uint32_t);
HAL_StatusTypeDef HAL_ADC_Start(ADC_HandleTypeDef *);
HAL_StatusTypeDef HAL_ADC_Stop(ADC_HandleTypeDef *);
HAL_StatusTypeDef HAL_ADC_PollForConversion(ADC_HandleTypeDef *,uint32_t);
uint32_t HAL_ADC_GetValue(ADC_HandleTypeDef *);
#endif

void NVIC_SystemReset(void);
