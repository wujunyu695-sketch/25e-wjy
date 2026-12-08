"""编译工程中实际HAL接收启动函数，注入检查/启用IDLE之间的错误中断。无硬件操作。"""
from pathlib import Path
import subprocess

ROOT = Path(__file__).resolve().parents[2]
source = (ROOT/'Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_uart.c').read_text(encoding='utf-8-sig')
begin = source.index('HAL_StatusTypeDef HAL_UARTEx_ReceiveToIdle_DMA(')
brace = source.index('{', begin)
depth = 1
end = brace+1
while depth:
    depth += (source[end] == '{') - (source[end] == '}')
    end += 1
function = source[begin:end]
prefix = r'''
#include <stdint.h>
#include <stddef.h>
#include <assert.h>
#include <stdio.h>
typedef enum {HAL_OK,HAL_ERROR,HAL_BUSY} HAL_StatusTypeDef;
enum {HAL_UART_STATE_READY=0, HAL_UART_STATE_BUSY_RX=1,
      HAL_UART_RECEPTION_STANDARD=0, HAL_UART_RECEPTION_TOIDLE=1,
      HAL_UART_RXEVENT_TC=0, USART_CR1_IDLEIE=16};
typedef struct {uint32_t CR1;} USART_TypeDef;
typedef struct {uint32_t RxState, ReceptionType, RxEventType; USART_TypeDef *Instance;} UART_HandleTypeDef;
static uint32_t irq_mask;
static int inject_error, pending_error, early_error;
static HAL_StatusTypeDef start_result;
static UART_HandleTypeDef *active;
static void error_irq(void) {
    active->Instance->CR1 &= ~USART_CR1_IDLEIE;
    active->ReceptionType = HAL_UART_RECEPTION_STANDARD;
    active->RxState = HAL_UART_STATE_READY;
}
static uint32_t __get_PRIMASK(void) {return irq_mask;}
static void __disable_irq(void) {irq_mask=1;}
static void __set_PRIMASK(uint32_t mask) {
    irq_mask=mask;
    if(!mask && pending_error) {pending_error=0;error_irq();}
}
static void clear_idle(UART_HandleTypeDef *h) {
    active=h;
    if(inject_error) {
        inject_error=0;
        if(irq_mask) pending_error=1; else error_irq();
    }
}
#define __HAL_UART_CLEAR_IDLEFLAG(h) clear_idle(h)
#define ATOMIC_SET_BIT(reg,mask) ((reg)|=(mask))
#define ATOMIC_CLEAR_BIT(reg,mask) ((reg)&=~(mask))
static HAL_StatusTypeDef UART_Start_Receive_DMA(UART_HandleTypeDef *h,uint8_t *p,uint16_t n) {
    (void)p;(void)n;active=h;
    if(start_result==HAL_OK)h->RxState=HAL_UART_STATE_BUSY_RX;
    if(early_error)error_irq();
    return start_result;
}
'''
suffix = r'''
static void reset(UART_HandleTypeDef *h,USART_TypeDef *u) {
    *u=(USART_TypeDef){0};*h=(UART_HandleTypeDef){0,0,0,u};
    irq_mask=inject_error=pending_error=early_error=0;start_result=HAL_OK;
}
int main(void) {
    UART_HandleTypeDef h;USART_TypeDef u;uint8_t data[8];
    reset(&h,&u);inject_error=1;
    HAL_UARTEx_ReceiveToIdle_DMA(&h,data,8);
    assert(h.ReceptionType==HAL_UART_RECEPTION_STANDARD);
    assert(!(u.CR1&USART_CR1_IDLEIE)); /* 旧代码在此失败：错误停止后又开启IDLE */
    assert(irq_mask==0);
    reset(&h,&u);assert(HAL_UARTEx_ReceiveToIdle_DMA(&h,data,8)==HAL_OK);
    assert(u.CR1&USART_CR1_IDLEIE);
    reset(&h,&u);early_error=1;
    assert(HAL_UARTEx_ReceiveToIdle_DMA(&h,data,8)==HAL_ERROR);
    assert(!(u.CR1&USART_CR1_IDLEIE));
    reset(&h,&u);start_result=HAL_ERROR;
    assert(HAL_UARTEx_ReceiveToIdle_DMA(&h,data,8)==HAL_ERROR);
    assert(!(u.CR1&USART_CR1_IDLEIE));
    reset(&h,&u);irq_mask=1;
    assert(HAL_UARTEx_ReceiveToIdle_DMA(&h,data,8)==HAL_OK);
    assert(irq_mask==1);__set_PRIMASK(0);
    reset(&h,&u);h.RxState=HAL_UART_STATE_BUSY_RX;
    assert(HAL_UARTEx_ReceiveToIdle_DMA(&h,data,8)==HAL_BUSY);
    reset(&h,&u);assert(HAL_UARTEx_ReceiveToIdle_DMA(&h,NULL,8)==HAL_ERROR);
    puts("PASS HAL IDLE: injected error race, start failure, normal start, prior IRQ mask and invalid/busy input");
}
'''
out=ROOT/'build/host-tests';out.mkdir(parents=True,exist_ok=True)
c=out/'uart_idle_race.c';exe=out/'uart_idle_race.exe'
c.write_text(prefix+function+suffix,encoding='utf-8')
subprocess.run(['C:/Program Files/JetBrains/CLion 2026.2.2/bin/mingw/bin/gcc.exe',
                '-std=c11','-Wall','-Wextra',str(c),'-o',str(exe)],check=True)
subprocess.run([str(exe)],check=True)
