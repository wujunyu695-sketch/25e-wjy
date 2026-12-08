#ifndef GIMBAL_CONTROL_H
#define GIMBAL_CONTROL_H
#include "EMM_motor.h"
#include "PID.h"

/* 两轴使用独立串口，驱动地址均为1。角度单位为云台轴的度，速度为电机RPM。 */
/* yaw使用已完成正反向8度测试的参数；pitch保留原值，待通信恢复后复测。 */
#define GIMBAL_YAW_KP 1.20f
#define GIMBAL_YAW_KI 0.0f
#define GIMBAL_YAW_KD 0.0f
#define GIMBAL_PITCH_KP 0.20f
#define GIMBAL_PITCH_KI 0.0f
#define GIMBAL_PITCH_KD 0.0f
#define GIMBAL_MAX_SPEED_RPM 5.0f
#define GIMBAL_YAW_DEADBAND_DEG 0.15f
#define GIMBAL_PITCH_DEADBAND_DEG 0.5f
#define GIMBAL_INTEGRAL_LIMIT_RPM 2.0f
#define GIMBAL_ACCELERATION 1U
#define GIMBAL_PERIOD_MS 20U
#define GIMBAL_FAULT_QUERY_MS 50U // 故障诊断最多20条/秒；位置每100ms刷新，不自动恢复运动
#define GIMBAL_POSITION_TIMEOUT_MS 200U
#define GIMBAL_FLAGS_TIMEOUT_MS 600U
#define GIMBAL_START_DELAY_MS 2000U
#define GIMBAL_HOME_POLL_MS 100U
#define GIMBAL_HOME_TIMEOUT_MS 30000U
#define GIMBAL_HOME_SPEED_RPM 2U
/* 2 RPM约12°/s；单圈就近最远约180°，25秒给启停过程留出余量。 */
#define GIMBAL_HOME_DRIVER_TIMEOUT_MS 25000U
/* 传动比=电机转角/云台转角；正方向需实测。修改方向时同步改变命令和反馈。 */
#define GIMBAL_YAW_RATIO 1.0f
#define GIMBAL_PITCH_RATIO 1.0f
#define GIMBAL_YAW_DIRECTION 1.0f
#define GIMBAL_PITCH_DIRECTION 1.0f
#define GIMBAL_YAW_MIN_ANGLE_DEG (-180.0f)
#define GIMBAL_YAW_MAX_ANGLE_DEG 180.0f
#define GIMBAL_PITCH_MIN_ANGLE_DEG (-90.0f)
#define GIMBAL_PITCH_MAX_ANGLE_DEG 90.0f

typedef enum { GIMBAL_YAW = 0, GIMBAL_PITCH = 1 } Gimbal_Axis_e;
typedef enum {
    GIMBAL_STOPPED, GIMBAL_ENABLING, GIMBAL_CHECKING,
    GIMBAL_ANGLE, GIMBAL_JOG, GIMBAL_FAULT, GIMBAL_STOPPING,
    GIMBAL_HOMING, GIMBAL_HOME_SETTING
} Gimbal_State_e;
typedef enum {
    GIMBAL_FAULT_NONE, GIMBAL_FAULT_UART, GIMBAL_FAULT_REPLY,
    GIMBAL_FAULT_POSITION, GIMBAL_FAULT_DRIVER, GIMBAL_FAULT_LIMIT,
    GIMBAL_FAULT_LINK
} Gimbal_Fault_e;
typedef struct {
    float kp, ki, kd, max_speed_rpm, deadband_deg;
    float minimum_angle_deg, maximum_angle_deg;
} Gimbal_Settings_t;
typedef struct {
    Gimbal_Settings_t settings;
    PID_t angle_pid;
    Gimbal_State_e state;
    Gimbal_Fault_e fault;
    bool uart_ready, zero_ready, position_fresh, reached, stop_confirmed;
    bool mechanical_home_saved;
    float zero_motor_deg, actual_angle_deg, target_angle_deg, angle_error_deg;
    float actual_speed_rpm, output_speed_rpm;
    int16_t command_speed_rpm;
    uint32_t position_age_ms, sample_count, sample_interval_ms;
} Gimbal_Control_t;
extern Gimbal_Control_t gimbal_control[2];

void Gimbal_Init(bool yaw_ready, bool pitch_ready);
void Gimbal_Task(void); // 主循环唯一的步进电机报文调度入口
bool Gimbal_Set_Target_Angle(uint8_t axis, float angle_deg);
bool Gimbal_Move_Relative(uint8_t axis, float delta_deg); // 基于最新实际角度，不累加旧目标
bool Gimbal_Jog(uint8_t axis, float rpm, uint32_t duration_ms); // 限时慢转，仍检查位置与限位
bool Gimbal_Zero_Current(uint8_t axis); // 软件零点，非机械回零；先停止
bool Gimbal_Set_Mechanical_Home(uint8_t axis); // 保存驱动器单圈机械原点并启用上电就近回零
bool Gimbal_Configure(uint8_t axis, const Gimbal_Settings_t *settings);
void Gimbal_Stop(uint8_t axis);
void Gimbal_Stop_All(void);
void Gimbal_Link_Lost(void);
bool Gimbal_Any_Active(void);
bool Gimbal_Requires_Link(void); // 只对用户发起的运动要求蓝牙心跳
bool Gimbal_All_Stopped_Confirmed(void);
#endif
