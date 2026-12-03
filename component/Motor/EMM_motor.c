// Emm V5双轴协议：yaw走USART1，pitch走USART2；串口参数为115200、8N1。


/*********************************************************************************************************
 *                                              函数实现
 *********************************************************************************************************/
/*********************************************************************************************************
 *                                              包含头文件
 *********************************************************************************************************/
#include "EMM_motor.h"
#include "bsp_motor_uart.h"
#include <string.h>
typedef struct {
    uint8_t address, frame_buffer[32];
    unsigned frame_length;
    uint32_t send_time_ms, stream_epoch, ambiguous_since;
    bool ambiguous_reply;
} EMM_Channel_t;
static EMM_Channel_t motor_channels[2];
static uint8_t selected_channel;
EMM_Motor_Feedback_t emm_motor_feedback, emm_pitch_feedback;
#define motor_address motor_channels[selected_channel].address
#define receive_frame_buffer motor_channels[selected_channel].frame_buffer
#define receive_frame_length motor_channels[selected_channel].frame_length
#define command_send_time_ms motor_channels[selected_channel].send_time_ms
static EMM_Motor_Feedback_t *const yaw_feedback_address = &emm_motor_feedback;
#define motor_feedback_current (*EMM_Motor_Feedback_Selected())
static EMM_Motor_Feedback_t *EMM_Motor_Feedback_Selected(void) {
    return selected_channel ? &emm_pitch_feedback : yaw_feedback_address;
}
/* 兼容原来的yaw反馈变量，同时保留pitch独立反馈。 */
bool EMM_Motor_Select(uint8_t channel) {
    if (channel >= 2) return false;
    selected_channel = channel;
    return true;
}
/**
 * @brief 初始化单台电机协议状态，地址须与驱动菜单一致。
 */
void EMM_Motor_Init(uint8_t address) {
    motor_channels[selected_channel].stream_epoch = BSP_MotorUART_Stream_Epoch(selected_channel);
    motor_channels[selected_channel].ambiguous_reply = false;
    motor_address = address;
    receive_frame_length = 0;
    memset(&motor_feedback_current, 0, sizeof motor_feedback_current);
}
/**
 * @brief 判断是否有尚未收到应答的串口请求。
 */
bool EMM_Motor_Busy(void) {
    return motor_feedback_current.pending_function != 0;
}
/**
 * @brief 获取实际位置、转速和驱动状态反馈。
 */
const EMM_Motor_Feedback_t *EMM_Motor_Feedback(void) {
    return &motor_feedback_current;
}
/**
 * @brief 统一提交命令，限制同一时刻只有一个待应答请求。
 */
static EMM_Motor_Result_e EMM_Send_Command(uint8_t *command_data, uint16_t data_length) {
    if (EMM_Motor_Busy())
        return EMM_BUSY;
    command_data[0] = motor_address;
    if (BSP_MotorUART_Send_Channel(selected_channel, command_data, data_length) != HAL_OK) {
        motor_feedback_current.reply = EMM_REPLY_IO_ERROR;
        return EMM_IO_ERROR;
    }
    motor_feedback_current.pending_function = command_data[1];
    motor_feedback_current.reply = EMM_REPLY_WAITING;
    command_send_time_ms = HAL_GetTick();
    return EMM_OK;
}
/**
 * @brief 发送使能或失能报文，不自动重复发送。
 */
EMM_Motor_Result_e EMM_Motor_Enable(bool enable) {
    uint8_t command_data[] = {0, 0xF3, 0xAB, enable ? 1 : 0, 0, 0x6B};
    return EMM_Send_Command(command_data, sizeof command_data);
}
/**
 * @brief 发送位置模式报文；脉冲数表示目标位移或绝对坐标。
 */
EMM_Motor_Result_e EMM_Motor_Move_Pulses(int32_t pulse_count, uint16_t speed_rpm, uint8_t acceleration,
                                         bool absolute) {
    if (!speed_rpm || speed_rpm > 3000)
        return EMM_INVALID;
    uint32_t pulse_magnitude = pulse_count < 0 ? (uint32_t)(-(int64_t)pulse_count) : (uint32_t)pulse_count;
    uint8_t command_data[] = {0,
                              0xFD,
                              pulse_count < 0 ? 1 : 0,
                              (uint8_t)(speed_rpm >> 8),
                              (uint8_t)speed_rpm,
                              acceleration,
                              (uint8_t)(pulse_magnitude >> 24),
                              (uint8_t)(pulse_magnitude >> 16),
                              (uint8_t)(pulse_magnitude >> 8),
                              (uint8_t)pulse_magnitude,
                              absolute ? 1 : 0,
                              0,
                              0x6B};
    EMM_Motor_Result_e result = EMM_Send_Command(command_data, sizeof command_data);
    if (result == EMM_OK) {
        motor_feedback_current.reached = false;
        motor_feedback_current.flags_valid = false;
    }
    return result;
}
/**
 * @brief 发送持续速度模式命令，正值CW、负值CCW，单位RPM。
 */
EMM_Motor_Result_e EMM_Motor_Set_Speed(int16_t speed_rpm, uint8_t acceleration) {
    int32_t speed_magnitude = speed_rpm < 0 ? -(int32_t)speed_rpm : speed_rpm;
    if (speed_magnitude > 3000)
        return EMM_INVALID;
    uint8_t command_data[] = {0,
                              0xF6,
                              speed_rpm < 0 ? 1 : 0,
                              (uint8_t)(speed_magnitude >> 8),
                              (uint8_t)speed_magnitude,
                              acceleration,
                              0,
                              0x6B};
    return EMM_Send_Command(command_data, sizeof command_data);
}
/**
 * @brief 立即停止；允许抢占尚未完成的普通查询。
 */
EMM_Motor_Result_e EMM_Motor_Stop(void) {
    if (EMM_Motor_Busy()) {
        motor_channels[selected_channel].ambiguous_reply = true;
        motor_channels[selected_channel].ambiguous_since = HAL_GetTick();
    }
    motor_feedback_current.pending_function = 0;
    uint8_t command_data[] = {0, 0xFE, 0x98, 0, 0x6B};
    return EMM_Send_Command(command_data, sizeof command_data);
}
/**
 * @brief 封装地址、查询功能码和固定校验字节。
 */
static EMM_Motor_Result_e EMM_Query_Parameter(uint8_t function_code) {
    uint8_t command_data[] = {0, function_code, 0x6B};
    return EMM_Send_Command(command_data, sizeof command_data);
}
/**
 * @brief 查询实际累计位置，反馈编码值按65536计数每圈换算。
 */
EMM_Motor_Result_e EMM_Motor_Read_Position(void) {
    return EMM_Query_Parameter(0x36);
}
/**
 * @brief 查询驱动实测转速，单位RPM。
 */
EMM_Motor_Result_e EMM_Motor_Read_Speed(void) {
    return EMM_Query_Parameter(0x35);
}
/**
 * @brief 查询使能、到位、堵转和堵转保护标志。
 */
EMM_Motor_Result_e EMM_Motor_Read_Flags(void) {
    return EMM_Query_Parameter(0x3A);
}
/**
 * @brief 将当前坐标清零，此操作不执行机械回零。
 */
EMM_Motor_Result_e EMM_Motor_Zero_Position(void) {
    uint8_t command_data[] = {0, 0x0A, 0x6D, 0x6B};
    return EMM_Send_Command(command_data, sizeof command_data);
}
/* 设置单圈回零的机械原点。save=true 将零点写入驱动器内部存储。 */
EMM_Motor_Result_e EMM_Motor_Set_Single_Turn_Origin(bool save) {
    uint8_t command_data[] = {0, 0x93, 0x88, save ? 1U : 0U, 0x6B};
    return EMM_Send_Command(command_data, sizeof command_data);
}
EMM_Motor_Result_e EMM_Motor_Read_Homing_Parameters(void) {
    return EMM_Query_Parameter(0x22);
}
/* 修改回零参数，保留调用者读回的碰撞检测参数，仅更新回零模式/速度/上电触发等字段。 */
EMM_Motor_Result_e EMM_Motor_Set_Homing_Parameters(const EMM_Homing_Parameters_t *parameters, bool save) {
    if (!parameters || parameters->mode > 3 || parameters->speed_rpm == 0 ||
        parameters->timeout_ms == 0 || parameters->timeout_ms > 600000U) return EMM_INVALID;
    uint8_t command_data[] = {
        0, 0x4C, 0xAE, save ? 1U : 0U, parameters->mode, parameters->direction,
        (uint8_t)(parameters->speed_rpm >> 8), (uint8_t)parameters->speed_rpm,
        (uint8_t)(parameters->timeout_ms >> 24), (uint8_t)(parameters->timeout_ms >> 16),
        (uint8_t)(parameters->timeout_ms >> 8), (uint8_t)parameters->timeout_ms,
        (uint8_t)(parameters->collision_speed_rpm >> 8), (uint8_t)parameters->collision_speed_rpm,
        (uint8_t)(parameters->collision_current_ma >> 8), (uint8_t)parameters->collision_current_ma,
        (uint8_t)(parameters->collision_time_ms >> 8), (uint8_t)parameters->collision_time_ms,
        parameters->power_on_enabled ? 1U : 0U, 0x6B
    };
    return EMM_Send_Command(command_data, sizeof command_data);
}
EMM_Motor_Result_e EMM_Motor_Trigger_Homing(uint8_t mode) {
    if (mode > 3) return EMM_INVALID;
    uint8_t command_data[] = {0, 0x9A, mode, 0, 0x6B};
    return EMM_Send_Command(command_data, sizeof command_data);
}
EMM_Motor_Result_e EMM_Motor_Read_Homing_Status(void) {
    return EMM_Query_Parameter(0x3B);
}
/**
 * @brief 按功能码确定反馈长度，不将IDLE当作报文边界。
 */
static unsigned EMM_Get_Frame_Length(uint8_t function_code) {
    switch (function_code) {
    case 0x36:
        return 8;
    case 0x22:
        return 18;
    case 0x35:
        return 6;
    case 0xF6:
    case 0x3A:
    case 0xF3:
    case 0xFD:
    case 0xFE:
    case 0x0A:
    case 0x3B:
    case 0x93:
    case 0x4C:
    case 0x9A:
    case 0:
        return 4;
    default:
        return 0;
    }
}
/**
 * @brief 解码完整反馈，区分命令接受与实际到位。
 */
static void EMM_Decode_Feedback(const uint8_t *command_data) {
    uint8_t function_code = command_data[1];
    uint32_t current_time_ms = HAL_GetTick();
    bool success = true;
    ++motor_feedback_current.feedback_frame_count;
    /* 被抢占事务的通用错误没有功能码，无法证明属于STOP，不冒充拒绝或成功。 */
    EMM_Channel_t *channel = &motor_channels[selected_channel];
    if (channel->ambiguous_reply && current_time_ms - channel->ambiguous_since >= 200U)
        channel->ambiguous_reply = false;
    if (function_code == 0 && channel->ambiguous_reply) {
        ++motor_feedback_current.ambiguous_reply_count;
        return;
    }
    if (function_code == 0x36) {
        uint32_t pulse_magnitude = ((uint32_t)command_data[3] << 24) | ((uint32_t)command_data[4] << 16) |
                                   ((uint32_t)command_data[5] << 8) | command_data[6];
        motor_feedback_current.position_deg =
            (float)pulse_magnitude * (360.0f / 65536.0f) * (command_data[2] ? -1.0f : 1.0f);
        motor_feedback_current.position_update_time_ms = current_time_ms;
        motor_feedback_current.position_valid = true;
    } else if (function_code == 0x35) {
        motor_feedback_current.speed_rpm =
            (float)(((uint16_t)command_data[3] << 8) | command_data[4]) * (command_data[2] ? -1.0f : 1.0f);
        motor_feedback_current.speed_update_time_ms = current_time_ms;
        motor_feedback_current.speed_valid = true;
    } else if (function_code == 0x3A) {
        motor_feedback_current.enabled = (command_data[2] & 1) != 0;
        motor_feedback_current.reached = (command_data[2] & 2) != 0;
        motor_feedback_current.stalled = (command_data[2] & 4) != 0;
        motor_feedback_current.protection = (command_data[2] & 8) != 0;
        motor_feedback_current.status_update_time_ms = current_time_ms;
        motor_feedback_current.flags_valid = true;
    } else if (function_code == 0x22) {
        EMM_Homing_Parameters_t *parameters = &motor_feedback_current.homing_parameters;
        parameters->mode = command_data[2];
        parameters->direction = command_data[3];
        parameters->speed_rpm = ((uint16_t)command_data[4] << 8) | command_data[5];
        parameters->timeout_ms = ((uint32_t)command_data[6] << 24) | ((uint32_t)command_data[7] << 16) |
                                 ((uint32_t)command_data[8] << 8) | command_data[9];
        parameters->collision_speed_rpm = ((uint16_t)command_data[10] << 8) | command_data[11];
        parameters->collision_current_ma = ((uint16_t)command_data[12] << 8) | command_data[13];
        parameters->collision_time_ms = ((uint16_t)command_data[14] << 8) | command_data[15];
        parameters->power_on_enabled = command_data[16] != 0;
        motor_feedback_current.homing_parameters_valid = true;
        success = true;
    } else if (function_code == 0x3B) {
        motor_feedback_current.homing_status = command_data[2];
        motor_feedback_current.homing_status_valid = true;
        success = true;
    } else {
        if (function_code == 0xFD && command_data[2] == 0x9F) {
            ++motor_feedback_current.position_reached_count;
            return;
        }
        success = function_code != 0 && command_data[2] == 2;
    }
    if (motor_feedback_current.pending_function &&
        (function_code == motor_feedback_current.pending_function || function_code == 0)) {
        motor_feedback_current.last_function = motor_feedback_current.pending_function;
        motor_feedback_current.last_status = command_data[2];
        motor_feedback_current.reply = success ? EMM_REPLY_OK : EMM_REPLY_REJECTED;
        if (!success) {
            motor_feedback_current.failed_function = motor_feedback_current.pending_function;
            motor_feedback_current.failed_status = command_data[2];
            motor_feedback_current.failed_reply = EMM_REPLY_REJECTED;
            motor_feedback_current.failed_time_ms = current_time_ms;
        }
        if (motor_feedback_current.pending_function >= 0xF0 || motor_feedback_current.pending_function == 0x0A) {
            motor_feedback_current.last_action_function = motor_feedback_current.pending_function;
            motor_feedback_current.last_action_status = command_data[2];
            motor_feedback_current.last_action_reply = motor_feedback_current.reply;
            motor_feedback_current.action_reply_ms = current_time_ms;
        }
        motor_feedback_current.pending_function = 0;
    }
}
/**
 * @brief 在主循环解析接收字节流，并检查命令应答是否超时。
 */
void EMM_Motor_Task(void) {
    EMM_Channel_t *channel = &motor_channels[selected_channel];
    uint32_t epoch = BSP_MotorUART_Stream_Epoch(selected_channel);
    if (epoch != channel->stream_epoch) {
        channel->stream_epoch = epoch;
        receive_frame_length = 0;
        ++motor_feedback_current.stream_reset_count;
        if (EMM_Motor_Busy()) {
            motor_feedback_current.last_function = motor_feedback_current.pending_function;
            motor_feedback_current.failed_function = motor_feedback_current.pending_function;
            motor_feedback_current.failed_status = motor_feedback_current.last_status = 0;
            motor_feedback_current.failed_reply = motor_feedback_current.reply = EMM_REPLY_IO_ERROR;
            motor_feedback_current.failed_time_ms = HAL_GetTick();
            motor_feedback_current.pending_function = 0;
        }
    }
    uint8_t data_buffer[64];
    size_t data_length;
    while ((data_length = BSP_MotorUART_Read_Channel(selected_channel, data_buffer, sizeof data_buffer)) != 0) {
        for (size_t byte_index = 0; byte_index < data_length; ++byte_index) {
            /* 中断可在主循环解析期间报告断流；下次任务统一结束旧事务。 */
            if (BSP_MotorUART_Stream_Epoch(selected_channel) != channel->stream_epoch) return;
            if (receive_frame_length == sizeof receive_frame_buffer) {
                memmove(receive_frame_buffer, receive_frame_buffer + 1, --receive_frame_length);
                ++motor_feedback_current.invalid_frame_count;
            }
            receive_frame_buffer[receive_frame_length++] = data_buffer[byte_index];
            while (receive_frame_length) {
                if (receive_frame_buffer[0] != motor_address) {
                    memmove(receive_frame_buffer, receive_frame_buffer + 1, --receive_frame_length);
                    continue;
                }
                if (receive_frame_length < 2)
                    break;
                unsigned frame_length = EMM_Get_Frame_Length(receive_frame_buffer[1]);
                if (!frame_length) {
                    memmove(receive_frame_buffer, receive_frame_buffer + 1, --receive_frame_length);
                    ++motor_feedback_current.invalid_frame_count;
                    continue;
                }
                if (receive_frame_length < frame_length)
                    break;
                if (receive_frame_buffer[frame_length - 1] != 0x6B) {
                    memmove(receive_frame_buffer, receive_frame_buffer + 1, --receive_frame_length);
                    ++motor_feedback_current.invalid_frame_count;
                    continue;
                }
                EMM_Decode_Feedback(receive_frame_buffer);
                receive_frame_length -= frame_length;
                memmove(receive_frame_buffer, receive_frame_buffer + frame_length, receive_frame_length);
            }
        }
    }
    if (EMM_Motor_Busy() && (uint32_t)(HAL_GetTick() - command_send_time_ms) >= 200) {
        motor_feedback_current.failed_function = motor_feedback_current.pending_function;
        motor_feedback_current.failed_status = 0;
        motor_feedback_current.failed_reply = EMM_REPLY_TIMEOUT;
        motor_feedback_current.failed_time_ms = HAL_GetTick();
        motor_feedback_current.last_function = motor_feedback_current.pending_function;
        if (motor_feedback_current.pending_function >= 0xF0 || motor_feedback_current.pending_function == 0x0A) {
            motor_feedback_current.last_action_function = motor_feedback_current.pending_function;
            motor_feedback_current.last_action_status = 0;
            motor_feedback_current.last_action_reply = EMM_REPLY_TIMEOUT;
            motor_feedback_current.action_reply_ms = HAL_GetTick();
        }
        motor_feedback_current.pending_function = 0;
        motor_feedback_current.reply = EMM_REPLY_TIMEOUT;
        ++motor_feedback_current.command_timeout_count;
        // 超时后的迟到通用应答同样无法可靠归属到新事务。
        channel->ambiguous_reply = true;
        channel->ambiguous_since = HAL_GetTick();
        receive_frame_length = 0;
    }
}
