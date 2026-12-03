#include "vision_control.h"
#include "bsp_motor_uart.h"
#include "usart.h"
#include <math.h>
#include <string.h>
Vision_Control_t vision_control;
static uint32_t command_time_ms[2], flags_time_ms[2];
static bool axis_started[2];
static int16_t last_command_speed[2];

static void Vision_Clear_Output(void) {
    PID_Clear(&vision_control.yaw_pid);
    PID_Clear(&vision_control.pitch_pid);
    vision_control.yaw_target_rpm = 0;
    vision_control.pitch_target_rpm = 0;
}
void Vision_Init(UART_HandleTypeDef *pitch_uart) {
    memset(&vision_control, 0, sizeof vision_control);
    memset(command_time_ms, 0, sizeof command_time_ms);
    memset(flags_time_ms, 0, sizeof flags_time_ms);
    memset(axis_started, 0, sizeof axis_started);
    memset(last_command_speed, 0, sizeof last_command_speed);
    PID_Init(&vision_control.yaw_pid, VISION_YAW_KP, VISION_YAW_KI, VISION_YAW_KD,
             VISION_MAX_SPEED_RPM, VISION_INTEGRAL_LIMIT_RPM);
    PID_Init(&vision_control.pitch_pid, VISION_PITCH_KP, VISION_PITCH_KI, VISION_PITCH_KD,
             VISION_MAX_SPEED_RPM, VISION_INTEGRAL_LIMIT_RPM);
    EMM_Motor_Select(0);
    EMM_Motor_Init(VISION_YAW_ADDRESS);
    EMM_Motor_Select(1);
    EMM_Motor_Init(VISION_PITCH_ADDRESS);
    EMM_Motor_Select(0);
    vision_control.yaw_uart_ready = BSP_MotorUART_Init() == HAL_OK;
    if (pitch_uart) Vision_Bind_Pitch_UART(pitch_uart);
    /* 上电保持不追踪，不发送原来10RPM持续转动测试。 */
}
bool Vision_Bind_Pitch_UART(UART_HandleTypeDef *pitch_uart) {
    if (vision_control.pitch_uart_ready) return false;
    if (BSP_MotorUART_Bind(1, pitch_uart) != HAL_OK) return false;
    vision_control.pitch_uart_ready = BSP_MotorUART_Init_Channel(1) == HAL_OK;
    return vision_control.pitch_uart_ready;
}
bool Vision_Set_Enabled(bool enabled) {
    if (enabled && (!vision_control.yaw_uart_ready || !vision_control.pitch_uart_ready)) return false;
    if (enabled && !vision_control.enabled) {
        /* 重新启动时重新使能并确认两台电机状态；清除旧目标，等新相机帧。 */
        vision_control.axis_state[0] = vision_control.axis_state[1] = 0;
        vision_control.target_valid = false;
    }
    vision_control.enabled = enabled;
    Vision_Clear_Output();
    return true;
}
static int16_t Vision_Axis_Calculate(PID_t *pid, float error, float direction, float interval_s) {
    if (fabsf(error) <= VISION_DEADBAND_PIXEL) {
        PID_Clear(pid);
        return 0;
    }
    /* PID内部误差=target-feedback，用feedback=-error使输出与输入误差同号。 */
    float output = PID_Calculate(pid, -error, 0.0f, interval_s) * direction;
    return (int16_t)lroundf(output);
}
bool Vision_Update_Error(float x_error_pixel, float y_error_pixel, bool target_valid) {
    uint32_t now = HAL_GetTick();
    if (!target_valid || !isfinite(x_error_pixel) || !isfinite(y_error_pixel) ||
        x_error_pixel < -320.0f || x_error_pixel > 320.0f ||
        y_error_pixel < -240.0f || y_error_pixel > 240.0f) {
        vision_control.target_valid = false;
        Vision_Clear_Output();
        return false;
    }
    uint32_t interval_ms = now - vision_control.camera_update_ms;
    bool first_frame = !vision_control.target_valid || interval_ms >= VISION_CAMERA_TIMEOUT_MS;
    if (first_frame) Vision_Clear_Output();
    float interval_s = first_frame ? 0.02f : (interval_ms ? interval_ms * 0.001f : 0.001f);
    vision_control.camera_update_ms = now;
    vision_control.x_error_pixel = x_error_pixel;
    vision_control.y_error_pixel = y_error_pixel;
    vision_control.target_valid = true;
    ++vision_control.frame_count;
    if (vision_control.enabled) {
        vision_control.yaw_target_rpm = Vision_Axis_Calculate(&vision_control.yaw_pid,
            x_error_pixel, VISION_YAW_DIRECTION, interval_s);
        vision_control.pitch_target_rpm = Vision_Axis_Calculate(&vision_control.pitch_pid,
            y_error_pixel, VISION_PITCH_DIRECTION, interval_s);
    }
    return true;
}
bool Vision_Update_Pixel(float x_pixel, float y_pixel, bool target_valid) {
    if (x_pixel < 0.0f || x_pixel >= VISION_IMAGE_WIDTH ||
        y_pixel < 0.0f || y_pixel >= VISION_IMAGE_HEIGHT) target_valid = false;
    return Vision_Update_Error(x_pixel - VISION_IMAGE_WIDTH * 0.5f,
                               VISION_IMAGE_HEIGHT * 0.5f - y_pixel, target_valid);
}
/** @brief 每轴独立应答状态机；不在等待应答时阻塞主循环。 */
static void Vision_Axis_Task(uint8_t axis, uint32_t now) {
    if (!(axis ? vision_control.pitch_uart_ready : vision_control.yaw_uart_ready)) return;
    EMM_Motor_Select(axis);
    EMM_Motor_Task();
    const EMM_Motor_Feedback_t *feedback = EMM_Motor_Feedback();
    if (EMM_Motor_Busy()) return;
    uint8_t *state = &vision_control.axis_state[axis];
    if (*state == 1) {
        *state = feedback->last_action_function == 0xF3 &&
                 feedback->last_action_reply == EMM_REPLY_OK ? 2 : 5;
    }
    if (*state == 3) {
        *state = feedback->reply == EMM_REPLY_OK && feedback->flags_valid &&
                 feedback->enabled && !feedback->stalled && !feedback->protection ? 4 : 5;
    }
    if (*state == 0 && vision_control.enabled) {
        vision_control.last_result[axis] = EMM_Motor_Enable(true);
        if (vision_control.last_result[axis] == EMM_OK) {
            *state = 1;
            axis_started[axis] = true;
        } else *state = 5;
        return;
    }
    if (*state == 2) {
        vision_control.last_result[axis] = EMM_Motor_Read_Flags();
        if (vision_control.last_result[axis] == EMM_OK) *state = 3;
        return;
    }
    if (!axis_started[axis]) return;
    /* 两轴任一故障时两轴目标归零；失联或未确认状态不能继续给非零速度。 */
    if ((feedback->flags_valid && (!feedback->enabled || feedback->stalled || feedback->protection)) ||
        feedback->last_action_reply == EMM_REPLY_REJECTED ||
        feedback->last_action_reply == EMM_REPLY_TIMEOUT) *state = 5;
    bool ready = *state == 4 && vision_control.axis_state[1U - axis] == 4 &&
                 feedback->flags_valid && now - feedback->status_update_time_ms < VISION_FLAGS_TIMEOUT_MS;
    int16_t speed = ready && vision_control.enabled && vision_control.target_valid ?
        (axis ? vision_control.pitch_target_rpm : vision_control.yaw_target_rpm) : 0;
    /* 状态查询与速度命令轮流占用各自串口，单路同一时刻只等待一个应答。 */
    /* 停车优先，避免失联时反复查询占用发送机会。 */
    if (speed == 0 && last_command_speed[axis] != 0) {
        vision_control.last_result[axis] = EMM_Motor_Set_Speed(0, VISION_ACCELERATION);
        if (vision_control.last_result[axis] == EMM_OK) last_command_speed[axis] = 0;
        command_time_ms[axis] = now;
    } else if (now - flags_time_ms[axis] >= VISION_FLAGS_PERIOD_MS) {
        vision_control.last_result[axis] = EMM_Motor_Read_Flags();
        flags_time_ms[axis] = now;
    } else if (now - command_time_ms[axis] >= VISION_COMMAND_PERIOD_MS) {
        vision_control.last_result[axis] = EMM_Motor_Set_Speed(speed, VISION_ACCELERATION);
        if (vision_control.last_result[axis] == EMM_OK) last_command_speed[axis] = speed;
        command_time_ms[axis] = now;
    }
}
void Vision_Task(void) {
    BSP_MotorUART_Task();
    uint32_t now = HAL_GetTick();
    if (vision_control.target_valid && now - vision_control.camera_update_ms >= VISION_CAMERA_TIMEOUT_MS) {
        vision_control.target_valid = false;
        Vision_Clear_Output();
    }
    Vision_Axis_Task(0, now);
    Vision_Axis_Task(1, now);
    EMM_Motor_Select(0); // 保持旧的单电机接口默认指向yaw
}
