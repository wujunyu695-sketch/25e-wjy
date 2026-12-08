#include "module_test.h"
#include "bsp_motor_uart.h"
#include "bsp_sensor_uart.h"
#include "usart.h"
#include "gimbal_control.h"
#include <string.h>

volatile Module_Test_t module_test;
static uint32_t gray_processed_frame;
static uint32_t previous_uart_errors, previous_uart_overflows, previous_uart_restarts;


bool Module_Test_Wheel_Run(int16_t a, int16_t b, uint32_t duration_ms) {
    module_test.wheel_start_pending = false;
    return BSP_Wheel_Run(a, b, duration_ms);
}
bool Module_Test_Wheel_Run_Continuous(int16_t a, int16_t b) {
    module_test.wheel_start_pending = false;
    return BSP_Wheel_Run_Continuous(a, b);
}
void Module_Test_Wheel_Stop(void) {
    module_test.wheel_start_pending = false;
    BSP_Wheel_Stop();
}

void Module_Test_Stepper_Stop_All(void) { Gimbal_Stop_All(); }

static uint32_t capture_start, capture_frame, capture_errors, capture_sum[8];
static uint16_t capture_min[8], capture_max[8], black_noise[8], white_noise[8];

bool Module_Test_Grayscale_Capture(bool white_surface) {
    if (module_test.gray_capture_state == 1 || module_test.gray_capture_state == 2) return false;
    if (!grayscale_raw.valid || HAL_GetTick() - grayscale_raw.update_time_ms > 100U) return false;
    /* 完成一轮后再次采集即开始新一轮，禁止与上轮另一颜色混用。 */
    if (module_test.black_captured && module_test.white_captured) {
        module_test.black_captured = module_test.white_captured = false;
    }
    if (white_surface) module_test.white_captured = false;
    else module_test.black_captured = false;
    grayscale.calibrated = grayscale.valid = false;
    grayscale.black_mask = 0;
    capture_start = HAL_GetTick();
    capture_frame = grayscale_raw.frame_count;
    capture_errors = grayscale_raw.error_count;
    memset(capture_sum, 0, sizeof capture_sum);
    for (unsigned i=0;i<8;++i) { capture_min[i]=4095; capture_max[i]=0; }
    module_test.gray_capture_progress = module_test.gray_capture_bad_mask = 0;
    module_test.gray_capture_state = white_surface ? 2 : 1;
    return true; // 仅表示开始，最终结果由状态字段反馈
}

void Module_Test_Grayscale_Capture_Task(void) {
    uint8_t state = module_test.gray_capture_state;
    if (state != 1 && state != 2) return;
    uint32_t elapsed = HAL_GetTick() - capture_start;
    if (elapsed >= GRAY_CAPTURE_TIMEOUT_MS || grayscale_raw.error_count != capture_errors) {
        module_test.gray_capture_state = 5; return;
    }
    if (elapsed < GRAY_CAPTURE_SETTLE_MS) { capture_frame=grayscale_raw.frame_count; return; }
    if (!grayscale_raw.valid || HAL_GetTick()-grayscale_raw.update_time_ms > 100U ||
        capture_frame == grayscale_raw.frame_count) return;
    /* 再丢弃等待结束后的首个完整发布帧，避免其中包含等待期的通道。 */
    if (!module_test.gray_capture_progress) {
        capture_frame=grayscale_raw.frame_count;
        module_test.gray_capture_progress=1; return;
    }
    capture_frame=grayscale_raw.frame_count;
    for (unsigned i=0;i<8;++i) {
        uint16_t value=grayscale_raw.raw[i];
        capture_sum[i]+=value;
        if(value<capture_min[i])capture_min[i]=value;
        if(value>capture_max[i])capture_max[i]=value;
    }
    if (++module_test.gray_capture_progress <= GRAY_CAPTURE_FRAMES) return;
    for (unsigned i=0;i<8;++i)
        if((unsigned)(capture_max[i]-capture_min[i])>GRAY_CAPTURE_MAX_NOISE)
            module_test.gray_capture_bad_mask |= (uint8_t)(1U<<i);
    if(module_test.gray_capture_bad_mask) {module_test.gray_capture_state=4;return;}
    for(unsigned i=0;i<8;++i) {
        uint16_t average=(uint16_t)((capture_sum[i]+GRAY_CAPTURE_FRAMES/2)/GRAY_CAPTURE_FRAMES);
        if(state==1){module_test.black[i]=average;black_noise[i]=capture_max[i]-capture_min[i];}
        else {module_test.white[i]=average;white_noise[i]=capture_max[i]-capture_min[i];}
    }
    if(state==1)module_test.black_captured=true;else module_test.white_captured=true;
    module_test.gray_capture_state=3;
    if(!module_test.black_captured || !module_test.white_captured)return;
    uint16_t black[8],white[8];
    bool polarity_error = false;
    for(unsigned i=0;i<8;++i) {
        black[i]=module_test.black[i];white[i]=module_test.white[i];
        int span=(int)white[i]-black[i];
        if (span <= 0) polarity_error = true;
        unsigned noise=black_noise[i]>white_noise[i]?black_noise[i]:white_noise[i];
        if(span<GRAYSCALE_MIN_CALIBRATION_SPAN || (unsigned)span<noise*GRAY_CAPTURE_NOISE_MARGIN)
            module_test.gray_capture_bad_mask |= (uint8_t)(1U<<i);
    }
    if (polarity_error) { module_test.gray_capture_state=7; return; }
    if(module_test.gray_capture_bad_mask || !Grayscale_Set_Calibration(black,white))
        module_test.gray_capture_state=6;
}

void Module_Test_Init(void) {
    memset((void *)&module_test, 0, sizeof module_test);
    module_test.motor_a_pwm_permille = MODULE_TEST_MOTOR_A_PWM_PERMILLE;
    module_test.motor_b_pwm_permille = MODULE_TEST_MOTOR_B_PWM_PERMILLE;
    module_test.wheel_duration_ms = 1000;
    /* 本次只测云台步进电机，上电不自动驱动车轮，避免车体意外移动。 */
    module_test.wheel_start_pending = false;
    gray_processed_frame = 0;
    module_test.wheel_ready = BSP_Wheel_Init() == HAL_OK;
    BSP_Grayscale_Init();
    Grayscale_Init();
    JY61P_Init();
    module_test.imu_uart_ready = BSP_SensorUART_Init() == HAL_OK;
    for (uint8_t axis = 0; axis < 2; ++axis) {
        EMM_Motor_Select(axis);
        EMM_Motor_Init(axis == 0 ? MODULE_TEST_YAW_ADDRESS : MODULE_TEST_PITCH_ADDRESS);
        UART_HandleTypeDef *motor_uart = axis == 0 ? &huart1 : &huart2;
        module_test.stepper_ready[axis] = BSP_MotorUART_Bind(axis, motor_uart) == HAL_OK &&
                                          BSP_MotorUART_Init_Channel(axis) == HAL_OK;
    }
    EMM_Motor_Select(0);
    Gimbal_Init(module_test.stepper_ready[0], module_test.stepper_ready[1]);
}

static void Module_Test_Command(void) {
    uint32_t command = module_test.command;
    if (command == MODULE_COMMAND_NONE) return;
    module_test.command = MODULE_COMMAND_NONE;
    ++module_test.command_count;
    switch (command) {
    case MODULE_COMMAND_WHEEL_CONTINUOUS:
        module_test.last_result = Module_Test_Wheel_Run_Continuous(module_test.motor_a_pwm_permille,
            module_test.motor_b_pwm_permille) ? EMM_OK : EMM_INVALID;
        break;
    case MODULE_COMMAND_STOP_ALL: {
        Module_Test_Wheel_Stop();
        Gimbal_Stop_All();
        module_test.last_result = EMM_OK;
        break;
    }
    case MODULE_COMMAND_WHEEL_RUN:
        module_test.last_result = Module_Test_Wheel_Run(module_test.motor_a_pwm_permille,
            module_test.motor_b_pwm_permille, module_test.wheel_duration_ms) ? EMM_OK : EMM_INVALID;
        break;
    case MODULE_COMMAND_WHEEL_STOP:
        Module_Test_Wheel_Stop(); module_test.last_result = EMM_OK; break;
    case MODULE_COMMAND_GRAY_CAPTURE_BLACK:
    case MODULE_COMMAND_GRAY_CAPTURE_WHITE:
        module_test.last_result = Module_Test_Grayscale_Capture(command == MODULE_COMMAND_GRAY_CAPTURE_WHITE) ?
                                  EMM_OK : EMM_INVALID;
        break;
    default: module_test.last_result = EMM_INVALID; break;
    }
}

void Module_Test_Task(void) {
    BSP_Grayscale_Task();
    Module_Test_Grayscale_Capture_Task();
    if (grayscale_raw.valid && grayscale_raw.frame_count != gray_processed_frame) {
        gray_processed_frame = grayscale_raw.frame_count;
        Grayscale_Update(grayscale_raw.raw, gray_processed_frame);
    }
    if (!grayscale_raw.valid) grayscale.valid = false;
    BSP_SensorUART_Task();
    if (previous_uart_errors != sensor_uart_debug.error_count ||
        previous_uart_overflows != sensor_uart_debug.overflow_count ||
        previous_uart_restarts != sensor_uart_debug.restart_count) {
        JY61P_Reset_Parser();
        previous_uart_errors = sensor_uart_debug.error_count;
        previous_uart_overflows = sensor_uart_debug.overflow_count;
        previous_uart_restarts = sensor_uart_debug.restart_count;
    }
    uint8_t received[64];
    size_t size = BSP_SensorUART_Read(received, sizeof received);
    JY61P_Input(received, size, HAL_GetTick());
    JY61P_Check_Timeout(HAL_GetTick());
    Module_Test_Command();
    Gimbal_Task();
}
