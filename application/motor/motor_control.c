// Emm V5 步进电机控制：USART1 PB6/PB7，115200、8N1。


/*********************************************************************************************************
 *                                              函数实现
 *********************************************************************************************************/
/*********************************************************************************************************
 *                                              包含头文件
 *********************************************************************************************************/
#include "motor_control.h"
#include "bsp_motor_uart.h"
#include <math.h>
#include <limits.h>
volatile Motor_Test_t motor_test = {.angle_deg = 18.0f, .speed_rpm = 10, .acceleration = 1};
const EMM_Motor_Feedback_t *g_motor_feedback;
static uint32_t motor_start_time_ms, feedback_query_time_ms;
static uint8_t feedback_query_index;
static bool motor_motion_active;
static uint32_t startup_step_time_ms;

// 内部函数声明
static void Motor_Startup_Control(const EMM_Motor_Feedback_t *feedback, uint32_t current_time_ms);
static void Motor_Test_Command_Control(void);
static void Motor_Feedback_Query(uint32_t current_time_ms);

/**
 * @brief 启动串口DMA接收，初始化上电测试状态。
 */
void Motor_Init(void) {
    EMM_Motor_Init(1);
    g_motor_feedback = EMM_Motor_Feedback();
    motor_test.receive_started = BSP_MotorUART_Init() == HAL_OK;
    motor_start_time_ms = HAL_GetTick();
    feedback_query_time_ms = motor_start_time_ms;
    startup_step_time_ms = motor_start_time_ms;
    motor_test.startup_state = 0;
    motor_motion_active = false;
}
/**
 * @brief 应用层使能接口，返回值表示本地提交结果。
 */
EMM_Motor_Result_e Motor_Enable(bool enable) {
    return EMM_Motor_Enable(enable);
}
/**
 * @brief 检查运动条件并把角度换算为命令脉冲。
 */
static EMM_Motor_Result_e Motor_Position_Control(float angle_deg, uint16_t speed_rpm, uint8_t acceleration,
                                                 bool absolute) {
    const EMM_Motor_Feedback_t *feedback = EMM_Motor_Feedback();
    if (EMM_Motor_Busy())
        return EMM_BUSY;

    if (!feedback->flags_valid || HAL_GetTick() - feedback->status_update_time_ms > 1000 ||
        !feedback->enabled || feedback->stalled || feedback->protection)
        return EMM_INVALID;
    if (!isfinite(angle_deg) || !speed_rpm || speed_rpm > 60 || !acceleration || acceleration > 10)
        return EMM_INVALID;
    if (motor_motion_active)
        return EMM_BUSY;
    double pulse_count = (double)angle_deg * MOTOR_PULSES_PER_REV / 360.0;
    if (pulse_count > INT32_MAX || pulse_count < INT32_MIN)
        return EMM_INVALID;
    int32_t target_pulses = (int32_t)(pulse_count + (pulse_count >= 0 ? 0.5 : -0.5));
    EMM_Motor_Result_e result = EMM_Motor_Move_Pulses(target_pulses, speed_rpm, acceleration, absolute);
    if (result == EMM_OK)
        motor_motion_active = true;
    return result;
}
/**
 * @brief 从当前位置再移动指定角度，单位度。
 */
EMM_Motor_Result_e Motor_Move_Relative(float angle_deg, uint16_t speed_rpm, uint8_t acceleration) {
    return Motor_Position_Control(angle_deg, speed_rpm, acceleration, false);
}
/**
 * @brief 运动到当前坐标系下指定角度，单位度。
 */
EMM_Motor_Result_e Motor_Move_Absolute(float angle_deg, uint16_t speed_rpm, uint8_t acceleration) {
    return Motor_Position_Control(angle_deg, speed_rpm, acceleration, true);
}
/**
 * @brief 在已确认使能且无保护时设置持续转速。
 */
EMM_Motor_Result_e Motor_Set_Speed(int16_t speed_rpm, uint8_t acceleration) {
    const EMM_Motor_Feedback_t *feedback = EMM_Motor_Feedback();
    if (EMM_Motor_Busy())
        return EMM_BUSY;
    if (!feedback->flags_valid || HAL_GetTick() - feedback->status_update_time_ms > 1000 ||
        !feedback->enabled || feedback->stalled || feedback->protection)
        return EMM_INVALID;
    if (speed_rpm < -60 || speed_rpm > 60 || !acceleration || acceleration > 10)
        return EMM_INVALID;
    EMM_Motor_Result_e result = EMM_Motor_Set_Speed(speed_rpm, acceleration);
    if (result == EMM_OK)
        motor_motion_active = true;
    return result;
}
/**
 * @brief 发送立即停止报文。
 */
EMM_Motor_Result_e Motor_Stop(void) {
    return EMM_Motor_Stop();
}
/**
 * @brief 静止状态下清零当前坐标。
 */
EMM_Motor_Result_e Motor_Zero_Position(void) {
    const EMM_Motor_Feedback_t *feedback = EMM_Motor_Feedback();
    if (!feedback->flags_valid || motor_motion_active ||
        HAL_GetTick() - feedback->status_update_time_ms > 1000)
        return EMM_INVALID;
    return EMM_Motor_Zero_Position();
}
/**
 * @brief 获取反馈结构体指针。
 */
const EMM_Motor_Feedback_t *Motor_Feedback(void) {
    return EMM_Motor_Feedback();
}
/**
 * @brief 主循环周期调用：处理通信、上电启动、人工命令及反馈查询。
 */
void Motor_Task(void) {
    BSP_MotorUART_Task();
    EMM_Motor_Task();
    uint32_t current_time_ms = HAL_GetTick();
    if (!motor_test.receive_started || current_time_ms - motor_start_time_ms < 2000)
        return;
    const EMM_Motor_Feedback_t *feedback = EMM_Motor_Feedback();
    if (feedback->flags_valid && (feedback->reached || !feedback->enabled || feedback->protection))
        motor_motion_active = false;
    if (feedback->last_function == 0xFD && feedback->reply == EMM_REPLY_REJECTED)
        motor_motion_active = false;

    Motor_Startup_Control(feedback, current_time_ms);
    Motor_Test_Command_Control();
    Motor_Feedback_Query(current_time_ms);
}

/** @brief 上电使能、状态确认、发送一次持续速度命令。 */
static void Motor_Startup_Control(const EMM_Motor_Feedback_t *feedback, uint32_t current_time_ms) {
    if (motor_test.command && motor_test.startup_state < 3)
        motor_test.startup_state = 5;
    if (motor_test.startup_state == 0 && !EMM_Motor_Busy()) {
        motor_test.result = Motor_Enable(true);
        motor_test.startup_state = motor_test.result == EMM_OK ? 1 : 4;
        startup_step_time_ms = current_time_ms;
    } else if (motor_test.startup_state == 1 && !EMM_Motor_Busy()) {
        if (feedback->last_action_function == 0xF3 && feedback->last_action_reply == EMM_REPLY_OK) {
            motor_test.startup_state = 2;
            startup_step_time_ms = current_time_ms;

            EMM_Motor_Read_Flags();
        } else
            motor_test.startup_state = 4;
    } else if (motor_test.startup_state == 2) {
        if (current_time_ms - startup_step_time_ms >= 2000)
            motor_test.startup_state = 4;
        else if (!EMM_Motor_Busy() && feedback->flags_valid &&
                 feedback->status_update_time_ms - startup_step_time_ms < 2000) {
            if (feedback->enabled && !feedback->stalled && !feedback->protection) {
                motor_test.result = Motor_Set_Speed(10, 1);
                motor_test.startup_state = motor_test.result == EMM_OK ? 3 : 4;
            } else
                motor_test.startup_state = 4;
        }
    }
}

/** @brief 处理一次人工命令，查询忙时等待，不自动重发运动命令。 */
static void Motor_Test_Command_Control(void) {
    uint32_t command = motor_test.command;
    if (command && (!EMM_Motor_Busy() || command == 5)) {
        EMM_Motor_Result_e result;
        switch (command) {
        case 1:
            result = Motor_Enable(true);
            break;
        case 2:
            result = Motor_Enable(false);
            break;
        case 3:
            result = Motor_Move_Relative(motor_test.angle_deg, motor_test.speed_rpm, motor_test.acceleration);
            break;
        case 4:
            result = Motor_Move_Absolute(motor_test.angle_deg, motor_test.speed_rpm, motor_test.acceleration);
            break;
        case 5:
            result = Motor_Stop();
            break;
        case 6:
            result = Motor_Zero_Position();
            break;
        default:
            result = EMM_INVALID;
            break;
        }
        motor_test.result = result;

        motor_test.command = 0;
        ++motor_test.command_execute_count;
    }
}

/** @brief 每100ms轮流查询状态、位置与转速。 */
static void Motor_Feedback_Query(uint32_t current_time_ms) {
    if (!motor_test.command && !EMM_Motor_Busy() && current_time_ms - feedback_query_time_ms >= 100) {
        if (feedback_query_index == 0)
            EMM_Motor_Read_Flags();
        else if (feedback_query_index == 1)
            EMM_Motor_Read_Position();
        else
            EMM_Motor_Read_Speed();
        feedback_query_index = (feedback_query_index + 1) % 3;
        feedback_query_time_ms = current_time_ms;
    }
}
