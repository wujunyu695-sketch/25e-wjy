#include "bsp_bluetooth_uart.h"
#include <assert.h>
#include <stdio.h>
static DMA_HandleTypeDef dma = {.Init={.Mode=DMA_CIRCULAR}};
UART_HandleTypeDef huart5 = {.hdmarx=&dma};
static uint8_t *buffer;
static unsigned inject_error;
HAL_StatusTypeDef HAL_UARTEx_ReceiveToIdle_DMA(UART_HandleTypeDef *u,uint8_t *p,uint16_t n) {
    assert(n==128);buffer=p;dma.remaining=128;
    if(inject_error){inject_error=0;u->ErrorCode=4;BSP_BluetoothUART_Error(u);}
    return HAL_OK;
}
HAL_StatusTypeDef HAL_UART_AbortReceive(UART_HandleTypeDef *u){(void)u;return HAL_OK;}
HAL_StatusTypeDef HAL_UART_Transmit_IT(UART_HandleTypeDef *u,const uint8_t *p,uint16_t n){(void)u;(void)p;(void)n;return HAL_OK;}
static void event(unsigned pos,unsigned callback){dma.remaining=128-pos;BSP_BluetoothUART_RxEvent(&huart5,callback);}
int main(void){
    uint8_t out[512];assert(BSP_BluetoothUART_Init()==HAL_OK);
    for(unsigned i=0;i<128;i++)buffer[i]=(uint8_t)i;
    event(120,120);assert(BSP_BluetoothUART_Read(out,512)==120);
    buffer[0]=200;buffer[1]=201;event(2,2);event(2,128);
    assert(BSP_BluetoothUART_Read(out,512)==10);
    assert(out[0]==120 && out[7]==127 && out[8]==200 && out[9]==201);
    event(2,64);assert(BSP_BluetoothUART_Read(out,512)==0);
    BSP_BluetoothUART_Error(&huart5);inject_error=1;BSP_BluetoothUART_Task();
    unsigned count=bluetooth_uart_debug.restart_count;BSP_BluetoothUART_Task();
    assert(bluetooth_uart_debug.restart_count==count+1);
    buffer[0]=42;event(1,1);assert(BSP_BluetoothUART_Read(out,512)==1 && out[0]==42);
    puts("PASS Bluetooth DMA: delayed TC/HT, wrap, restart race and recovery");
    return 0;
}
