#include "EMM_motor.h"
#include "bsp_motor_uart.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>
static uint8_t tx[32], rx[128]; static unsigned txlen, rxlen; static uint32_t tick;
uint32_t HAL_GetTick(void) { return tick; }
HAL_StatusTypeDef BSP_MotorUART_Send(const uint8_t *p,uint16_t n) { memcpy(tx,p,n);txlen=n;return HAL_OK; }
size_t BSP_MotorUART_Read(uint8_t *p,size_t n) { if(n>rxlen)n=rxlen;memcpy(p,rx,n);rxlen-=n;memmove(rx,rx+n,rxlen);return n; }
static void feed(const uint8_t *p,unsigned n) { memcpy(rx+rxlen,p,n);rxlen+=n;EMM_Motor_Task(); }
int main(void) {
 EMM_Motor_Init(1);
 assert(EMM_Motor_Enable(true)==EMM_OK);
 const uint8_t enable[]={1,0xF3,0xAB,1,0,0x6B}; assert(txlen==6 && !memcmp(tx,enable,6));
 assert(EMM_Motor_Read_Speed()==EMM_BUSY);
 const uint8_t ack[]={1,0xF3,2,0x6B};feed(ack,2);assert(EMM_Motor_Busy());feed(ack+2,2);
 assert(!EMM_Motor_Busy() && EMM_Motor_Feedback()->reply==EMM_REPLY_OK);
 assert(EMM_Motor_Move_Pulses(-160,10,1,false)==EMM_OK);
 const uint8_t Motor_Position_Control[]={1,0xFD,1,0,10,1,0,0,0,160,0,0,0x6B};assert(txlen==13 && !memcmp(tx,Motor_Position_Control,13));
 const uint8_t reject[]={1,0xFD,0xE2,0x6B};feed(reject,4);assert(EMM_Motor_Feedback()->reply==EMM_REPLY_REJECTED);
 assert(EMM_Motor_Read_Position()==EMM_OK);
 const uint8_t pos[]={0x99,1,0x36,1,0,1,0,0,0x6B,1,0x35,0,0,60,0x6B,1,0x3A,0x0F,0x6B};feed(pos,sizeof pos);
 const EMM_Motor_Feedback_t *f=EMM_Motor_Feedback();assert(f->position_deg==-360.0f && f->speed_rpm==60.0f);
 assert(f->enabled && f->reached && f->stalled && f->protection);
 assert(EMM_Motor_Read_Speed()==EMM_OK);tick+=200;EMM_Motor_Task();assert(f->reply==EMM_REPLY_TIMEOUT && f->command_timeout_count==1);
 const uint8_t bad[]={1,0x35,0,0,10,0,1,0x35,0,0,20,0x6B};feed(bad,sizeof bad);assert(f->speed_rpm==20.0f && f->invalid_frame_count);
 assert(EMM_Motor_Read_Flags()==EMM_OK);assert(EMM_Motor_Stop()==EMM_OK);assert(tx[1]==0xFE);
 const uint8_t stopped[]={1,0xFE,2,0x6B};feed(stopped,4);
 assert(EMM_Motor_Set_Speed(10,1)==EMM_OK);
 const uint8_t speedcmd[]={1,0xF6,0,0,10,1,0,0x6B};assert(txlen==8 && !memcmp(tx,speedcmd,8));
 const uint8_t speedack[]={1,0xF6,2,0x6B};feed(speedack,4);assert(!EMM_Motor_Busy() && f->last_action_reply==EMM_REPLY_OK);
 puts("PASS: packets, busy, split/concatenated feedback_frame_count, signed feedback, flags, rejection, timeout, resync, stop");
}
