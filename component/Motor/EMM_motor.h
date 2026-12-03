// Emm V5双轴协议：yaw走USART1，pitch走USART2；串口参数为115200、8N1。
#ifndef EMM_MOTOR_H
#define EMM_MOTOR_H

/*********************************************************************************************************
 *                                              包含头文件
 *********************************************************************************************************/
#include <stdbool.h>
#include <stdint.h>
// 枚举与结构体定义

/*********************************************************************************************************
 *                                              枚举与结构体定义
 *********************************************************************************************************/
typedef enum { EMM_OK, EMM_BUSY, EMM_INVALID, EMM_IO_ERROR } EMM_Motor_Result_e;
typedef enum {
    EMM_REPLY_NONE,
    EMM_REPLY_WAITING,
    EMM_REPLY_OK,
    EMM_REPLY_REJECTED,
    EMM_REPLY_TIMEOUT,
    EMM_REPLY_IO_ERROR
} EMM_Motor_Reply_e;
typedef struct {
    uint8_t mode;                 // 0：单圈就近回零
    uint8_t direction;            // 单圈方向回零方向
    uint16_t speed_rpm;           // 回零速度
    uint32_t timeout_ms;          // 回零超时
    uint16_t collision_speed_rpm;
    uint16_t collision_current_ma;
    uint16_t collision_time_ms;
    bool power_on_enabled;        // 上电自动触发回零
} EMM_Homing_Parameters_t;
typedef struct {
    float position_deg;               // 累计位置，单位：度
    float speed_rpm;                  // 转速，单位：RPM
    bool enabled;                     // 驱动使能状态
    bool reached;                     // 位置到位标志
    bool stalled;                     // 堵转标志
    bool protection;                  // 堵转保护标志
    bool position_valid;              // 位置反馈是否有效
    bool speed_valid;                 // 转速反馈是否有效
    bool flags_valid;                 // 状态反馈是否有效
    uint32_t position_update_time_ms; // 位置更新时刻，单位ms
    uint32_t speed_update_time_ms;    // 速度更新时刻，单位ms
    uint32_t status_update_time_ms;   // 状态更新时刻，单位ms
    uint32_t feedback_frame_count;    // 有效反馈帧累计数
    uint32_t stream_reset_count, ambiguous_reply_count; // 断流复位及归属不明的应答
    uint32_t invalid_frame_count;     // 错误帧累计数
    uint32_t command_timeout_count;   // 应答超时累计数
    uint8_t failed_function, failed_status; // 最近失败请求，后续STOP成功不会覆盖
    EMM_Motor_Reply_e failed_reply;
    uint32_t failed_time_ms;
    uint32_t position_reached_count;  // 到位事件累计数
    uint8_t last_function;
    uint8_t last_status;
    uint8_t pending_function;
    EMM_Motor_Reply_e reply;
    uint8_t last_action_function;
    uint8_t last_action_status;
    EMM_Motor_Reply_e last_action_reply;
    uint32_t action_reply_ms;
    EMM_Homing_Parameters_t homing_parameters;
    uint8_t homing_status;        // bit2：正在回零，bit3：回零失败
    bool homing_parameters_valid;
    bool homing_status_valid;
} EMM_Motor_Feedback_t;
// 电机反馈全局结构体，可直接在Monitor中展开观察。
extern EMM_Motor_Feedback_t emm_motor_feedback;
void EMM_Motor_Init(uint8_t address);
void EMM_Motor_Task(void);
bool EMM_Motor_Busy(void);
const EMM_Motor_Feedback_t *EMM_Motor_Feedback(void);
EMM_Motor_Result_e EMM_Motor_Enable(bool enable);

EMM_Motor_Result_e EMM_Motor_Move_Pulses(int32_t pulse_count, uint16_t speed_rpm, uint8_t acceleration,
                                         bool absolute);

EMM_Motor_Result_e EMM_Motor_Stop(void);
EMM_Motor_Result_e EMM_Motor_Set_Speed(int16_t speed_rpm, uint8_t acceleration);
EMM_Motor_Result_e EMM_Motor_Read_Position(void);
EMM_Motor_Result_e EMM_Motor_Read_Speed(void);
EMM_Motor_Result_e EMM_Motor_Read_Flags(void);
EMM_Motor_Result_e EMM_Motor_Zero_Position(void);
EMM_Motor_Result_e EMM_Motor_Set_Single_Turn_Origin(bool save);
EMM_Motor_Result_e EMM_Motor_Read_Homing_Parameters(void);
EMM_Motor_Result_e EMM_Motor_Set_Homing_Parameters(const EMM_Homing_Parameters_t *parameters, bool save);
EMM_Motor_Result_e EMM_Motor_Trigger_Homing(uint8_t mode);
EMM_Motor_Result_e EMM_Motor_Read_Homing_Status(void);
/* 仅主循环使用：选择后，现有报文函数作用于对应的独立串口。 */
bool EMM_Motor_Select(uint8_t channel);
extern EMM_Motor_Feedback_t emm_pitch_feedback;
#endif
