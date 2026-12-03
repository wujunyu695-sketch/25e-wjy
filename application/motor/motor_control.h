// Emm V5 步进电机控制：USART1 PB6/PB7，115200、8N1。
#ifndef MOTOR_CONTROL_H
#define MOTOR_CONTROL_H

/*********************************************************************************************************
 *                                              包含头文件
 *********************************************************************************************************/
#include "EMM_motor.h"

#define MOTOR_PULSES_PER_REV 3200U
/** @brief 初始化DMA与上电流程，仅在外设初始化后调用一次。 */
void Motor_Init(void);
/** @brief 主循环持续调用，不在中断中调用，不添加长时间阻塞。 */
void Motor_Task(void);
/** @brief 使能或失能；返回EMM_OK仅表示本地发送成功，须另查驱动应答。 */
EMM_Motor_Result_e Motor_Enable(bool enable);
/** @brief 相对运动：angle_deg单位度，speed_rpm单位RPM，acceleration为非零档位。 */
EMM_Motor_Result_e Motor_Move_Relative(float angle_deg, uint16_t speed_rpm, uint8_t acceleration);
/** @brief 绝对运动：目标基于当前零点，细分须与MOTOR_PULSES_PER_REV匹配。 */
EMM_Motor_Result_e Motor_Move_Absolute(float angle_deg, uint16_t speed_rpm, uint8_t acceleration);
/** @brief 立即停止，可抢占普通查询；串口断线时不能保证驱动收到。 */
EMM_Motor_Result_e Motor_Stop(void);

/** @brief 持续速度控制，正值CW、负值CCW、零值减速停止，当前测试范围±60RPM。 */
EMM_Motor_Result_e Motor_Set_Speed(int16_t speed_rpm, uint8_t acceleration);
/** @brief 静止时清当前坐标，不等同机械回零。 */
EMM_Motor_Result_e Motor_Zero_Position(void);
/** @brief 返回反馈地址；valid仅表示曾收到，实时性须检查更新时间。 */
const EMM_Motor_Feedback_t *Motor_Feedback(void);

/*********************************************************************************************************
 *                                              枚举与结构体定义
 *********************************************************************************************************/
typedef struct {
    uint32_t command; // 测试命令：1使能，2失能，3相对位置，4绝对位置，5停止，6清零
    float angle_deg;  // 位置目标，单位度
    uint16_t speed_rpm;
    uint8_t acceleration; // 加速度档位，非零档位越小越缓
    EMM_Motor_Result_e result;
    uint32_t command_execute_count;
    uint8_t receive_started;
    uint8_t startup_state; // 0等待，1使能应答，2状态确认，3已提交启动，4失败，5取消
} Motor_Test_t;
extern volatile Motor_Test_t motor_test;
extern const EMM_Motor_Feedback_t *g_motor_feedback;
#endif
