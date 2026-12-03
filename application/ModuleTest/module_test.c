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

bool Module_Test_Grayscale_Capture(bool white_surface) {
    if (!grayscale_raw.valid || HAL_GetTick() - grayscale_raw.update_time_ms > 100U) return false;
    for (uint8_t i = 0; i < 8; ++i) {
        if (white_surface) module_test.white[i] = grayscale_raw.raw[i];
        else module_test.black[i] = grayscale_raw.raw[i];
    }
    if (white_surface) module_test.white_captured = true;
    else module_test.black_captured = true;
    /* 重新校准时不继续使用旧的有效标志，避免混用新旧基准。 */
    grayscale.calibrated = false;
    grayscale.valid = false;
    if (!module_test.black_captured || !module_test.white_captured) return true;
    uint16_t black[8], white[8];
    for (uint8_t i = 0; i < 8; ++i) { black[i] = module_test.black[i]; white[i] = module_test.white[i]; }
    return Grayscale_Set_Calibration(black, white);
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
