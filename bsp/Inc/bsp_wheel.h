#ifndef BSP_WHEEL_H
#define BSP_WHEEL_H

#include "stm32f4xx_hal.h"
#include <stdbool.h>
#include <stdint.h>

/*********************************************************************************************************
 *                                              参数与数据
 *********************************************************************************************************/
#define WHEEL_SAMPLE_PERIOD_MS       10U
#define WHEEL_TEST_MAX_PERMILLE      500  // 底层允许最大50%占空比，与底盘闭环上限一致
#define WHEEL_TEST_MAX_DURATION_MS   5000U

/* 按小车安装位置命名：右轮=A通道，左轮=B通道；保持原有数组顺序。 */
typedef enum {
    WHEEL_RIGHT = 0,                // CN2，AO1/AO2，编码器PA6/PA7
    WHEEL_LEFT = 1                  // CN3，BO1/BO2，编码器PD12/PD13
} Wheel_Index_e;

typedef struct {
    int32_t count_per_10ms[2];       // [0]右轮A、[1]左轮B；采样增量正负表示计数方向
    int64_t total_count[2];          // 累计四倍频计数，未换算为圈数
    uint16_t counter[2];             // [0]右轮TIM3、[1]左轮TIM4原始CNT
    uint32_t sample_count;
    uint32_t sample_time_ms;
    uint32_t actual_interval_ms;     // 正常约10ms，暂停调试会影响观察
    int16_t pwm_permille[2];         // 有符号千分比：100=10%，-100=反向10%
    bool ready;
    bool running;
    bool continuous;               // true=持续输出，false=定时运行或已停止
} Wheel_Feedback_t;

extern volatile Wheel_Feedback_t wheel_feedback;
HAL_StatusTypeDef BSP_Wheel_Init(void);
/* 参数顺序为右轮A、左轮B；指定持续时间，到期在10ms定时中断中停止。 */
bool BSP_Wheel_Run(int16_t motor_a_pwm, int16_t motor_b_pwm, uint32_t duration_ms);
/* 参数顺序为右轮A、左轮B；调用一次持续运行，直到停止或下发新命令。 */
bool BSP_Wheel_Run_Continuous(int16_t motor_a_pwm, int16_t motor_b_pwm);
void BSP_Wheel_Stop(void);
/* 对64位累计计数及多字段做一致快照，不能直接在中断外拼读64位。 */
void BSP_Wheel_Get_Feedback(Wheel_Feedback_t *feedback);
void BSP_Wheel_Sample_IRQHandler(void);
#endif
