#ifndef VISION_CONTROL_H
#define VISION_CONTROL_H
#include "PID.h"
#include "EMM_motor.h"
#include "stm32f4xx_hal.h"
/*********************************************************************************************************
 *                                              控制参数宏定义
 *********************************************************************************************************/
#define VISION_IMAGE_WIDTH           640.0f
#define VISION_IMAGE_HEIGHT          480.0f
#define VISION_YAW_ADDRESS           1U
#define VISION_PITCH_ADDRESS         1U
/* 正误差对应的电机方向，调试时若误差越转越大，将对应轴改为-1。 */
#define VISION_YAW_DIRECTION         1.0f
#define VISION_PITCH_DIRECTION       1.0f
#define VISION_YAW_KP                0.03f  // RPM/像素，初始试验值，尚未整定
#define VISION_YAW_KI                0.0f   // RPM/(像素·秒)
#define VISION_YAW_KD                0.0f   // RPM·秒/像素
#define VISION_PITCH_KP              0.03f
#define VISION_PITCH_KI              0.0f
#define VISION_PITCH_KD              0.0f
#define VISION_MAX_SPEED_RPM         10.0f
#define VISION_INTEGRAL_LIMIT_RPM    2.0f
#define VISION_DEADBAND_PIXEL        4.0f
#define VISION_CAMERA_TIMEOUT_MS     200U
#define VISION_COMMAND_PERIOD_MS     20U
#define VISION_FLAGS_PERIOD_MS       200U
#define VISION_FLAGS_TIMEOUT_MS      600U
#define VISION_ACCELERATION          1U
/*********************************************************************************************************
 *                                              枚举与结构体定义
 *********************************************************************************************************/
typedef struct {
    PID_t yaw_pid, pitch_pid;
    float x_error_pixel, y_error_pixel; // 中心原点：右正、上正
    int16_t yaw_target_rpm, pitch_target_rpm;
    uint32_t camera_update_ms, frame_count;
    bool enabled, target_valid, yaw_uart_ready, pitch_uart_ready;
    uint8_t axis_state[2]; // 0待使能、1待应答、2查状态、3待状态、4就绪、5故障
    EMM_Motor_Result_e last_result[2];
} Vision_Control_t;
extern Vision_Control_t vision_control;
/* 替代旧Motor_Init/Task，两套控制任务不可同时运行。第二串口未配置可传NULL。 */
void Vision_Init(UART_HandleTypeDef *pitch_uart);
/* Cube完成第二串口配置后，在主循环中绑定一次；不自动选择引脚。 */
bool Vision_Bind_Pitch_UART(UART_HandleTypeDef *pitch_uart);
bool Vision_Set_Enabled(bool enabled);
/* 所有输入函数仅在主循环调用；中断接收请先缓存，解析完整帧后再调用。 */
bool Vision_Update_Error(float x_error_pixel, float y_error_pixel, bool target_valid);
/* 左上原点像素坐标转换：x-320、240-y。 */
bool Vision_Update_Pixel(float x_pixel, float y_pixel, bool target_valid);
void Vision_Task(void);
#endif
