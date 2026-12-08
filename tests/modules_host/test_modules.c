#include "bsp_wheel.h"
#include "wheel_encoder.h"
#include "bsp_grayscale.h"
#include "grayscale.h"
#include "bsp_sensor_uart.h"
#include "bsp_motor_uart.h"
#include "jy61p.h"
#include "module_test.h"
#include "main.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

GPIO_TypeDef mock_gpio_c, mock_gpio_e;
TIM_HandleTypeDef htim2 = {.autoreload=4199}, htim3, htim4, htim6;
ADC_HandleTypeDef hadc1;
static DMA_HandleTypeDef dma = {.Init={.Mode=DMA_CIRCULAR}};
UART_HandleTypeDef huart3 = {.hdmarx=&dma};
UART_HandleTypeDef huart1 = {.hdmarx=&dma}, huart2 = {.hdmarx=&dma};
static uint32_t tick, event_type;
static int inject_restart_error;
static uint8_t *dma_buffer;
static uint8_t *motor_dma[2];
static unsigned adc_channel_samples[8];
static HAL_StatusTypeDef adc_poll = HAL_OK;
static HAL_StatusTypeDef uart_tx_result = HAL_OK;
static unsigned yaw_tx_count[256], pitch_tx_count[256], pitch_motion_count;
static uint8_t yaw_last_tx[32], pitch_last_tx[32];

uint32_t HAL_GetTick(void) { return tick; }
void HAL_GPIO_WritePin(GPIO_TypeDef *p,uint16_t pins,GPIO_PinState state) {
    if(state) p->ODR |= pins; else p->ODR &= ~pins;
}
HAL_StatusTypeDef HAL_TIM_Encoder_Start(TIM_HandleTypeDef *p,uint32_t ch) { (void)p;(void)ch;return HAL_OK; }
HAL_StatusTypeDef HAL_TIM_PWM_Start(TIM_HandleTypeDef *p,uint32_t ch) {
    assert(p==&htim2 && (ch==TIM_CHANNEL_3 || ch==TIM_CHANNEL_4));
    return HAL_OK;
}
HAL_StatusTypeDef HAL_TIM_Base_Start_IT(TIM_HandleTypeDef *p) { (void)p;return HAL_OK; }
HAL_StatusTypeDef HAL_UARTEx_ReceiveToIdle_DMA(UART_HandleTypeDef *p,uint8_t *data,uint16_t size) {
    assert(size==128);
    if(p==&huart3)dma_buffer=data;
    else motor_dma[p==&huart1 ? 0 : 1]=data;
    if (inject_restart_error && p==&huart2) {
        inject_restart_error=0;p->ErrorCode=HAL_UART_ERROR_FE;BSP_MotorUART_Error(p);
    }
    return HAL_OK;
}
HAL_StatusTypeDef HAL_UART_Transmit(UART_HandleTypeDef *p,uint8_t *data,uint16_t size,uint32_t timeout) {
    (void)timeout;
    if (p == &huart1) {
        assert(size <= sizeof yaw_last_tx);
        memcpy(yaw_last_tx, data, size);
        ++yaw_tx_count[data[1]];
    } else if (p == &huart2) {
        assert(size <= sizeof pitch_last_tx);
        memcpy(pitch_last_tx, data, size);
        ++pitch_tx_count[data[1]];
        if (data[1] == 0xF3 || data[1] == 0xF6 || data[1] == 0xFD) ++pitch_motion_count;
    }
    return uart_tx_result;
}
uint32_t HAL_UARTEx_GetRxEventType(UART_HandleTypeDef *p) { (void)p;return event_type; }
HAL_StatusTypeDef HAL_UART_AbortReceive(UART_HandleTypeDef *p) { (void)p;return HAL_OK; }
HAL_StatusTypeDef HAL_ADC_Start(ADC_HandleTypeDef *p) { (void)p;return HAL_OK; }
HAL_StatusTypeDef HAL_ADC_Stop(ADC_HandleTypeDef *p) { (void)p;return HAL_OK; }
HAL_StatusTypeDef HAL_ADC_PollForConversion(ADC_HandleTypeDef *p,uint32_t timeout) { (void)p;assert(timeout==0);return adc_poll; }
uint32_t HAL_ADC_GetValue(ADC_HandleTypeDef *p) {
    (void)p;
    unsigned channel=(mock_gpio_c.BSRR>>1)&7;
    unsigned sample=adc_channel_samples[channel]++;
    return sample%9==0 ? 4000U : 100U*(channel+1); // 首次采样污染，必须丢弃
}

static void test_wheel(void) {
    assert(Wheel_Encoder_Delta(5,65530)==11);
    assert(Wheel_Encoder_Delta(65530,5)==-11);
    assert(Wheel_Encoder_Delta(100,100)==0);
    assert(Wheel_Encoder_Delta(200,100)==100);
    assert(BSP_Wheel_Init()==HAL_OK);
    assert(htim2.compare[2]==0 && htim2.compare[3]==0 && !wheel_feedback.running);
    assert(!BSP_Wheel_Run(WHEEL_TEST_MAX_PERMILLE + 1,0,1000));
    assert(BSP_Wheel_Run(WHEEL_TEST_MAX_PERMILLE,-WHEEL_TEST_MAX_PERMILLE,1000));
    assert(wheel_feedback.pwm_permille[0] == WHEEL_TEST_MAX_PERMILLE);
    assert(wheel_feedback.pwm_permille[1] == -WHEEL_TEST_MAX_PERMILLE);
    assert(!BSP_Wheel_Run(100,0,0));
    assert(!BSP_Wheel_Run(100,0,5001));
    assert(BSP_Wheel_Run(100,-200,20));
    assert(htim2.compare[2]==420 && htim2.compare[3]==840);
    assert(mock_gpio_e.ODR==(MOTOR_A_IN1_Pin|MOTOR_B_IN2_Pin));
    tick=10;htim3.counter=20;htim4.counter=65526;BSP_Wheel_Sample_IRQHandler();
    assert(wheel_feedback.count_per_10ms[0]==20 && wheel_feedback.count_per_10ms[1]==-10);
    assert(wheel_feedback.running && wheel_feedback.actual_interval_ms==10);
    tick=20;htim3.counter=25;htim4.counter=65520;BSP_Wheel_Sample_IRQHandler();
    assert(!wheel_feedback.running && htim2.compare[2]==0 && htim2.compare[3]==0);
    Wheel_Feedback_t snapshot;BSP_Wheel_Get_Feedback(&snapshot);
    assert(snapshot.total_count[0]==25 && snapshot.total_count[1]==-16);
    tick=0xfffffff0U;assert(BSP_Wheel_Run(100,0,20));
    tick=4;BSP_Wheel_Sample_IRQHandler();assert(!wheel_feedback.running);
    assert(!BSP_Wheel_Run_Continuous(WHEEL_TEST_MAX_PERMILLE + 1, 0));
    assert(BSP_Wheel_Run_Continuous(200, -200));
    tick=60000;BSP_Wheel_Sample_IRQHandler();
    assert(wheel_feedback.running && wheel_feedback.continuous);
    assert(htim2.compare[2]==840 && htim2.compare[3]==840);
    BSP_Wheel_Stop();
    assert(!wheel_feedback.running && !wheel_feedback.continuous);
    assert(htim2.compare[2]==0 && htim2.compare[3]==0);
    assert(BSP_Wheel_Run_Continuous(100,100));
    assert(BSP_Wheel_Run(100,100,20));
    tick+=20;BSP_Wheel_Sample_IRQHandler();assert(!wheel_feedback.running);
    /* 两路起始CNT不同，注入相同增量，验证采样逻辑不引入通道倍率差。 */
    int64_t expected_total[2] = {wheel_feedback.total_count[0], wheel_feedback.total_count[1]};
    static const int32_t increments[] = {0, 200, 600, -200, -600, 32767, -32767};
    for (unsigned sample = 0; sample < 10000; ++sample) {
        int32_t delta = increments[sample % (sizeof increments / sizeof increments[0])];
        htim3.counter = (uint16_t)((int32_t)htim3.counter + delta);
        htim4.counter = (uint16_t)((int32_t)htim4.counter + delta);
        tick += 10;
        BSP_Wheel_Sample_IRQHandler();
        for (unsigned motor = 0; motor < 2; ++motor) {
            expected_total[motor] += delta;
            assert(wheel_feedback.count_per_10ms[motor] == delta);
            assert(wheel_feedback.total_count[motor] == expected_total[motor]);
        }
        assert(wheel_feedback.actual_interval_ms == 10);
    }
    puts("PASS encoder symmetry: 10000 paired samples, stop/reverse/wrap and independent totals");
    puts("PASS wheel: signed wrap, independent PWM, limits, 10ms count, timed stop and tick wrap");
}

static void test_gray(void) {
    tick=0;BSP_Grayscale_Init();
    for(unsigned i=0;i<200 && grayscale_raw.frame_count==0;i++){BSP_Grayscale_Task();++tick;}
    assert(grayscale_raw.valid && grayscale_raw.frame_count==1);
    for(unsigned i=0;i<8;i++) assert(grayscale_raw.raw[i]==100*(i+1));
    uint16_t old[8];memcpy(old,grayscale_raw.raw,sizeof old);
    adc_poll=HAL_TIMEOUT;
    for(unsigned i=0;i<10;i++){++tick;BSP_Grayscale_Task();}
    assert(grayscale_raw.error_count>0 && !grayscale_raw.valid);
    assert(!memcmp(old,grayscale_raw.raw,sizeof old));adc_poll=HAL_OK;
    Grayscale_Init();Grayscale_Update(old,1);assert(!grayscale.valid);
    uint16_t black[8],white[8],raw[8];
    for(unsigned i=0;i<8;i++){black[i]=1000;white[i]=3000;raw[i]=0;}
    assert(Grayscale_Set_Calibration(black,white));
    Grayscale_Update(raw,1);assert(grayscale.black_mask==255 && grayscale.normalized[0]==0);
    for(unsigned i=0;i<8;i++)raw[i]=2000;
    Grayscale_Update(raw,2);assert(grayscale.black_mask==255); // 滞回保留黑态
    for(unsigned i=0;i<8;i++)raw[i]=4095;
    Grayscale_Update(raw,3);assert(grayscale.black_mask==0 && grayscale.normalized[0]==1000);
    for(unsigned i=0;i<8;i++){black[i]=3000;white[i]=1000;raw[i]=1000;}
    assert(!Grayscale_Set_Calibration(black,white));Grayscale_Update(raw,4);
    assert(!grayscale.calibrated && !grayscale.valid);
    white[0]=3000;assert(!Grayscale_Set_Calibration(black,white));
    puts("PASS grayscale: mux order, discard/average, incomplete-frame protection, calibration, clamp, hysteresis");
}

static void rx_event(uint32_t kind,uint16_t position) {
    event_type=kind;BSP_SensorUART_RxEvent(&huart3,position);
}
static void test_dma_fifo(void) {
    assert(BSP_SensorUART_Init()==HAL_OK);
    for(unsigned i=0;i<128;i++)dma_buffer[i]=(uint8_t)i;
    rx_event(HAL_UART_RXEVENT_IDLE,70);
    rx_event(HAL_UART_RXEVENT_HT,64); // 延迟的半满事件不能重复制入
    rx_event(HAL_UART_RXEVENT_TC,128);
    rx_event(HAL_UART_RXEVENT_IDLE,128); // 同位置重复通知
    uint8_t output[512];assert(BSP_SensorUART_Read(output,sizeof output)==128);
    for(unsigned i=0;i<128;i++)assert(output[i]==i);
    dma_buffer[0]=200;dma_buffer[1]=201;rx_event(HAL_UART_RXEVENT_IDLE,2);
    assert(BSP_SensorUART_Read(output,sizeof output)==2 && output[0]==200 && output[1]==201);
    BSP_SensorUART_Error(&huart3);BSP_SensorUART_Task();
    assert(sensor_uart_debug.restart_count==1);
    for(unsigned loop=0;loop<5;loop++){rx_event(HAL_UART_RXEVENT_HT,64);rx_event(HAL_UART_RXEVENT_TC,128);}
    assert(sensor_uart_debug.overflow_count==129);
    assert(BSP_SensorUART_Read(output,sizeof output)==511);
    puts("PASS DMA FIFO: HT/TC/IDLE, duplicate event, ring wrap, overflow and restart");
}

static void test_motor_dma(void) {
    assert(BSP_MotorUART_Bind(0,&huart1)==HAL_OK);
    assert(BSP_MotorUART_Bind(1,&huart1)==HAL_ERROR);
    assert(BSP_MotorUART_Bind(1,&huart2)==HAL_OK);
    assert(BSP_MotorUART_Init_Channel(0)==HAL_OK && BSP_MotorUART_Init_Channel(1)==HAL_OK);
    uint8_t output[128];
    for(unsigned loop=0;loop<3;loop++) {
        for(unsigned i=0;i<128;i++)motor_dma[0][i]=(uint8_t)(i+loop);
        huart1.hdmarx->remaining=64;event_type=HAL_UART_RXEVENT_HT;BSP_MotorUART_RxEvent(&huart1,64);
        huart1.hdmarx->remaining=128;event_type=HAL_UART_RXEVENT_TC;BSP_MotorUART_RxEvent(&huart1,128);
        assert(BSP_MotorUART_Read_Channel(0,output,sizeof output)==128);
        for(unsigned i=0;i<128;i++)assert(output[i]==(uint8_t)(i+loop));
        assert(BSP_MotorUART_Read_Channel(1,output,sizeof output)==0);
    }
    huart2.hdmarx->remaining=127;motor_dma[1][0]=2;event_type=HAL_UART_RXEVENT_IDLE;BSP_MotorUART_RxEvent(&huart2,1);
    assert(BSP_MotorUART_Read_Channel(1,output,sizeof output)==1 && output[0]==2);
    assert(motor_uart_debug.rx_bytes==384 && pitch_uart_debug.rx_bytes==1);
    /* IDLE先处理回绕后的字节，TC迟到：不得重复搬运上一圈。 */
    assert(BSP_MotorUART_Init_Channel(1)==HAL_OK);
    for(unsigned i=0;i<128;i++)motor_dma[1][i]=(uint8_t)i;
    huart2.hdmarx->remaining=8;
    BSP_MotorUART_RxEvent(&huart2,120);
    assert(BSP_MotorUART_Read_Channel(1,output,128)==120);
    motor_dma[1][0]=200;motor_dma[1][1]=201;
    huart2.hdmarx->remaining=126;event_type=HAL_UART_RXEVENT_IDLE;
    BSP_MotorUART_RxEvent(&huart2,2);
    event_type=HAL_UART_RXEVENT_TC;BSP_MotorUART_RxEvent(&huart2,128);
    assert(BSP_MotorUART_Read_Channel(1,output,128)==10);
    for(unsigned i=0;i<8;i++)assert(output[i]==120+i);
    assert(output[8]==200 && output[9]==201);
    assert(BSP_MotorUART_Read_Channel(1,output,128)==0);
    /* 接收半包后出错：必须结束旧请求，丢弃半包，下一完整帧可正常解析。 */
    EMM_Motor_Select(1);EMM_Motor_Init(1);
    assert(EMM_Motor_Read_Position()==EMM_OK);
    motor_dma[1][2]=1;motor_dma[1][3]=0x36;motor_dma[1][4]=0;
    huart2.hdmarx->remaining=123;BSP_MotorUART_RxEvent(&huart2,5);EMM_Motor_Task();
    huart2.ErrorCode=HAL_UART_ERROR_FE;BSP_MotorUART_Error(&huart2);
    inject_restart_error=1;BSP_MotorUART_Task();
    uint32_t restarts=pitch_uart_debug.restart_count;
    BSP_MotorUART_Task();assert(pitch_uart_debug.restart_count==restarts+1);
    EMM_Motor_Task();assert(!EMM_Motor_Busy());
    assert(emm_pitch_feedback.reply==EMM_REPLY_IO_ERROR);
    assert(pitch_uart_debug.framing_errors==2);
    assert(EMM_Motor_Read_Position()==EMM_OK);
    uint8_t position[]={1,0x36,0,0,0,1,0,0x6B};
    memcpy(motor_dma[1],position,8);huart2.hdmarx->remaining=120;
    BSP_MotorUART_RxEvent(&huart2,8);EMM_Motor_Task();
    assert(emm_pitch_feedback.reply==EMM_REPLY_OK && emm_pitch_feedback.position_valid);
    assert(EMM_Motor_Read_Position()==EMM_OK);assert(EMM_Motor_Stop()==EMM_OK);
    uint8_t replies[]={1,0,0xEE,0x6B,1,0xFE,2,0x6B};
    memcpy(motor_dma[1]+8,replies,4);huart2.hdmarx->remaining=116;
    BSP_MotorUART_RxEvent(&huart2,12);EMM_Motor_Task();
    assert(EMM_Motor_Busy() && emm_pitch_feedback.ambiguous_reply_count==1);
    memcpy(motor_dma[1]+12,replies+4,4);huart2.hdmarx->remaining=112;
    BSP_MotorUART_RxEvent(&huart2,16);EMM_Motor_Task();
    assert(!EMM_Motor_Busy() && emm_pitch_feedback.reply==EMM_REPLY_OK);
    EMM_Motor_Select(0);
    puts("PASS motor DMA: consecutive full cycles without IDLE and independent UART buffers");
}

static void test_capture(void) {
    memset((void*)&module_test,0,sizeof module_test);Grayscale_Init();
    grayscale_raw.valid=true;grayscale_raw.update_time_ms=tick;
    for(unsigned color=0;color<2;++color){
        assert(Module_Test_Grayscale_Capture(color!=0));
        Module_Test_Grayscale_Capture_Task();assert(module_test.gray_capture_progress==0);
        tick+=300;
        for(unsigned n=0;n<33;++n){
            ++grayscale_raw.frame_count;grayscale_raw.update_time_ms=tick;
            for(unsigned i=0;i<8;++i)grayscale_raw.raw[i]=color?3000:1000;
            Module_Test_Grayscale_Capture_Task();
        }
    }
    assert(grayscale.calibrated);Grayscale_Update(grayscale_raw.raw,100);
    assert(grayscale.black_mask==0 && module_test.black[0]==1000);
    assert(Module_Test_Grayscale_Capture(false));
    assert(!module_test.white_captured && !grayscale.calibrated);
    tick+=300;
    for(unsigned n=0;n<33;++n){
        ++grayscale_raw.frame_count;grayscale_raw.update_time_ms=tick;
        grayscale_raw.raw[0]=n%2?500:1000;Module_Test_Grayscale_Capture_Task();
    }
    assert(module_test.gray_capture_state==4 && !module_test.black_captured);
    assert(Module_Test_Grayscale_Capture(false));tick+=8000;
    Module_Test_Grayscale_Capture_Task();assert(module_test.gray_capture_state==5);
    // 反向参考值不能变成有效黑白判断。
    memset((void*)&module_test,0,sizeof module_test);
    for(unsigned color=0;color<2;++color) {
        grayscale_raw.update_time_ms=tick;
        assert(Module_Test_Grayscale_Capture(color!=0));
        tick+=300;
        for(unsigned n=0;n<33;++n) {
            ++grayscale_raw.frame_count;grayscale_raw.update_time_ms=tick;
            for(unsigned i=0;i<8;++i)grayscale_raw.raw[i]=color?1000:3000;
            Module_Test_Grayscale_Capture_Task();
        }
    }
    assert(module_test.gray_capture_state==7 && module_test.gray_capture_bad_mask==255);
    assert(!grayscale.calibrated && !grayscale.valid);
    puts("PASS gray capture: fresh frames, polarity rejection, new session, instability, timeout");
}

static void make_angle(uint8_t frame[11],int16_t x,int16_t y,int16_t z) {
    memset(frame,0,11);frame[0]=0x55;frame[1]=0x53;
    int16_t values[3]={x,y,z};
    for(unsigned i=0;i<3;i++){frame[2+i*2]=(uint8_t)values[i];frame[3+i*2]=(uint8_t)((uint16_t)values[i]>>8);}
    for(unsigned i=0;i<10;i++)frame[10]=(uint8_t)(frame[10]+frame[i]);
}
static void test_imu(void) {
    uint8_t frame[11];make_angle(frame,16384,-16384,8192);JY61P_Init();
    JY61P_Input(frame,4,100);assert(!jy61p_feedback.angle_valid);
    JY61P_Input(frame+4,7,100);assert(jy61p_feedback.angle_valid);
    assert(fabsf(jy61p_feedback.angle_deg[0]-90)<0.001f && fabsf(jy61p_feedback.angle_deg[1]+90)<0.001f);
    frame[10]^=1;JY61P_Input(frame,11,200);assert(jy61p_feedback.checksum_error_count==1);
    frame[10]^=1;uint8_t garbage[]={0x80,0x55,0x01};JY61P_Input(garbage,sizeof garbage,210);
    for(unsigned i=0;i<3;i++)JY61P_Input(frame,11,220);
    assert(jy61p_feedback.angle_frame_count>=3 && jy61p_feedback.angle_deg[2]==45);
    JY61P_Check_Timeout(720);assert(!jy61p_feedback.angle_valid);
    JY61P_Input(frame,11,0xfffffff0U);JY61P_Check_Timeout(20);assert(jy61p_feedback.angle_valid);
    puts("PASS IMU: split frames, signed angle, checksum, resync, freshness and tick wrap");
}
/* 上电先读取驱动器保存的原点设置；未得到配置反馈前不得使能或运动。 */
static void test_startup(int scenario) {
    (void)scenario;
    tick = 0; Module_Test_Init();
    tick = 1999; Module_Test_Task();
    assert(yaw_tx_count[0xF3] == 0 && pitch_tx_count[0xF6] == 0);
    tick = 2000; Module_Test_Task();
    assert(yaw_last_tx[1] == 0x22 && pitch_last_tx[1] == 0x22);
    assert(yaw_tx_count[0xF3] == 0 && pitch_tx_count[0xF6] == 0);
    assert(!wheel_feedback.running);
    tick = 3000; Module_Test_Task();
    assert(yaw_tx_count[0xF6] == 0 && pitch_tx_count[0xF6] == 0);
    puts("PASS startup: read persistent home settings without autonomous enable or motion");
}
int main(int argc, char **argv) {
    if (argc == 2) test_startup(atoi(argv[1]));
    else {test_wheel();test_gray();test_dma_fifo();test_motor_dma();test_imu();test_capture();}
    return 0;
}
