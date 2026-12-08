#ifndef MODULE_TEST_H
#define MODULE_TEST_H
#include "EMM_motor.h"
#include "bsp_wheel.h"
#include "bsp_grayscale.h"
#include "grayscale.h"
#include "jy61p.h"

#define MODULE_TEST_YAW_ADDRESS 1U
#define MODULE_TEST_PITCH_ADDRESS 1U

/* 底盘手动PWM测试参数；千分比200=20%，负值反转。上电不自动执行。 */
#define MODULE_TEST_MOTOR_A_PWM_PERMILLE 200  // 右轮：AO1/AO2，编码器PA6/PA7
#define MODULE_TEST_MOTOR_B_PWM_PERMILLE 200  // 左轮：BO1/BO2，编码器PD12/PD13
typedef enum {
    MODULE_COMMAND_NONE = 0,
    MODULE_COMMAND_WHEEL_RUN = 1,
    MODULE_COMMAND_WHEEL_STOP = 2,
    MODULE_COMMAND_GRAY_CAPTURE_BLACK = 3,
    MODULE_COMMAND_GRAY_CAPTURE_WHITE = 4,
    MODULE_COMMAND_WHEEL_CONTINUOUS = 9,
    MODULE_COMMAND_STOP_ALL = 10
} Module_Command_e;

#define GRAY_CAPTURE_FRAMES 32U
#define GRAY_CAPTURE_SETTLE_MS 300U
#define GRAY_CAPTURE_TIMEOUT_MS 8000U
#define GRAY_CAPTURE_MAX_NOISE 80U
#define GRAY_CAPTURE_NOISE_MARGIN 4U
typedef struct {
    uint32_t command;               // 先改参数，最后写命令；主循环消费后清零
    int16_t motor_a_pwm_permille;   // 右轮A；默认200，即20%；手动运行命令的参数
    int16_t motor_b_pwm_permille;   // 左轮B；正负是电气转向，尚未统一车体前进方向
    uint32_t wheel_duration_ms;
    int32_t last_result;            // 0成功、1忙、2参数/校准无效、3IO失败
    uint32_t command_count;
    bool wheel_ready, stepper_ready[2], imu_uart_ready;
    bool black_captured, white_captured;
    uint8_t gray_capture_state; // 0空闲 1采黑 2采白 3成功 4波动过大 5超时 6黑白对比不足 7白值不大于黑值
    uint8_t gray_capture_progress, gray_capture_bad_mask;
    uint16_t black[8], white[8];    // RAM校准值，掉电不保存
    bool wheel_start_pending;      // 兼容旧遥控接口，当前始终禁止底盘上电启动
    bool wheel_start_ok;
} Module_Test_t;
extern volatile Module_Test_t module_test;

void Module_Test_Init(void);
void Module_Test_Task(void);
/* 主循环直接调用的测试接口；参数顺序为右轮A、左轮B。 */
bool Module_Test_Wheel_Run(int16_t a_permille, int16_t b_permille, uint32_t duration_ms);
bool Module_Test_Wheel_Run_Continuous(int16_t a_permille, int16_t b_permille);
void Module_Test_Wheel_Stop(void);
void Module_Test_Stepper_Stop_All(void);
bool Module_Test_Grayscale_Capture(bool white_surface);
void Module_Test_Grayscale_Capture_Task(void);
#endif
