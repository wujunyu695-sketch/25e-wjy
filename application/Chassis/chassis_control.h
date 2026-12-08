#ifndef CHASSIS_CONTROL_H
#define CHASSIS_CONTROL_H
#include "PID.h"
#include <stdint.h>
#include <stdbool.h>

/*********************************************************************************************************
 *                         底盘参数：速度单位为编码器四倍频计数/10ms，PWM为千分比
 *********************************************************************************************************/
#define CHASSIS_BASE_SPEED_DEFAULT       350.0f
#define CHASSIS_MAX_SPEED                2000.0f
#define CHASSIS_SPEED_RAMP_PER_SECOND    400.0f
#define CHASSIS_DELTA_SPEED_LIMIT        250.0f
#define CHASSIS_PWM_LIMIT                500.0f   // 速度闭环最大50%占空比，单位为千分比
#define CHASSIS_SPEED_INTEGRAL_LIMIT     CHASSIS_PWM_LIMIT // 允许积分维持稳态PWM，饱和时停止继续累加
#define CHASSIS_ANGLE_KP                 3.255f     // 2026-12-04基础速度350实测保存；已验证短时直行和左右10度转弯
#define CHASSIS_ANGLE_KI                 0.0f
#define CHASSIS_ANGLE_KD                 0.287f
#define CHASSIS_SPEED_KP                 1.856f     // PWM千分比 / (计数/10ms)
#define CHASSIS_SPEED_KI                 0.825f     // PWM千分比 / ((计数/10ms)*秒)
#define CHASSIS_SPEED_KD                 0.002f
#define CHASSIS_LEFT_SPEED_KP           4.065f
#define CHASSIS_LEFT_SPEED_KI           0.725f
#define CHASSIS_LEFT_SPEED_KD           0.007f
/* CHASSIS_SPEED_K*为右轮默认值，左轮使用独立宏。 */
#define CHASSIS_RIGHT_ENCODER_SIGN       (+1)
#define CHASSIS_LEFT_ENCODER_SIGN        (-1)
#define CHASSIS_RIGHT_OUTPUT_SIGN        (+1)
#define CHASSIS_LEFT_OUTPUT_SIGN         (+1)
#define CHASSIS_YAW_SIGN                 (+1.0f)  // 整车约定：逆时针为正，装车后手转验证
/* 90度参考航向变化时间，可通过蓝牙在停车时调节0.01~3秒；不代表实际车身转弯时间。
 * Bezier导数界限按所选时间缩放，保证静止起止的90度规划不会被限幅拉长。 */
#define CHASSIS_TURN_90_DURATION_S       0.1f
#define CHASSIS_TURN_MIN_DURATION_S      0.01f
#define CHASSIS_TURN_RATE_LIMIT          4500.0f
#define CHASSIS_TURN_ACCEL_LIMIT         180000.0f
#define CHASSIS_TURN_SETTLED_RATE        8.0f
#define CHASSIS_IMU_MAX_AGE_MS           250U
#define CHASSIS_OUTPUT_LEASE_MS          50U     // 主循环不再更新时，TIM6中断撤销PWM
#define CHASSIS_ZERO_SETTLE_MS           1000U
#define CHASSIS_ZERO_WINDOW_MS           1000U
#define CHASSIS_ZERO_MIN_FRAMES          10U
#define CHASSIS_ZERO_SPAN_DEG            2.0f

typedef enum { CHASSIS_HEADING_MODE = 1 } Chassis_Mode_e;
typedef enum {
    CHASSIS_FAULT_NONE, CHASSIS_FAULT_IMU, CHASSIS_FAULT_SAMPLE,
    CHASSIS_FAULT_OUTPUT, CHASSIS_FAULT_LINK, CHASSIS_FAULT_TRACK
} Chassis_Fault_e;
typedef struct {
    float base_speed, target_yaw_deg;
    float angle_kp, angle_ki, angle_kd;
    float speed_kp, speed_ki, speed_kd; // 右轮
    float left_speed_kp, left_speed_ki, left_speed_kd; // 左轮
} Chassis_Settings_t;
typedef struct {
    Chassis_Settings_t settings;
    PID_t angle_pid, speed_pid[2];          // [0]右、[1]左，参数和积分状态均独立
    float yaw_zero_deg, yaw_deg, yaw_error_deg;
    float turn_90_duration_s; // 蓝牙可调，重启恢复源码默认值
    float reference_yaw_deg; // 五次轨迹当前给角度PID的参考值；settings保存最终目标
    float yaw_rate_deg_s;    // 相邻有效IMU帧计算的实际角速度
    bool heading_trajectory_active;
    float ramp_speed, delta_speed, motion_speed; // motion_speed由上层状态机设置，保留手动基础速度参数
    float speed_feedback[2], speed_target[2];
    int16_t pwm[2];
    bool running, yaw_zero_ready, speed_saturated[2], angle_saturated;
    Chassis_Mode_e mode;
    Chassis_Fault_e fault;
    uint32_t sample_count, control_count, imu_age_ms, sample_interval_ms;
} Chassis_Control_t;
extern Chassis_Control_t chassis_control;
void Chassis_Control_Init(void);
void Chassis_Control_Task(void);
bool Chassis_Control_Configure(const Chassis_Settings_t *settings);
bool Chassis_Control_Start(void);
void Chassis_Control_Stop(Chassis_Fault_e fault);
bool Chassis_Control_Zero_Current(void);   // 停车且姿态新鲜时，立即把当前方向作为零点
bool Chassis_Control_Zero(void);           // 只在停车时重新开始稳定采样归零
bool Chassis_Control_Set_Target(float target_deg);
bool Chassis_Control_Turn(float relative_deg); // 触发时当前航向+角度；调用一次，不在循环里重复累加
bool Chassis_Control_Set_Motion(float speed, float target_deg); // 连续更新目标，不清除PID历史
#endif
