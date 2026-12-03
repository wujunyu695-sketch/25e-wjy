#include "bsp_wheel.h"
#include "wheel_encoder.h"
#include "tim.h"
#include "main.h"

volatile Wheel_Feedback_t wheel_feedback;
static uint16_t previous_counter[2];
static uint32_t run_start_ms, run_duration_ms;

/*********************************************************************************************************
 *                                              底层电机与编码器
 *********************************************************************************************************/
static void Wheel_Set_Output(uint8_t motor, int16_t pwm) {
    /* 四轮修改版：U27 PWMA=PA2/TIM2_CH3，PWMB=PA3/TIM2_CH4。 */
    uint32_t channel = motor == 0 ? TIM_CHANNEL_3 : TIM_CHANNEL_4;
    uint16_t input1 = motor == 0 ? MOTOR_A_IN1_Pin : MOTOR_B_IN1_Pin;
    uint16_t input2 = motor == 0 ? MOTOR_A_IN2_Pin : MOTOR_B_IN2_Pin;
    /* 同方向闭环更新只改CCR，避免每10ms把PWM和方向人为拉低。
     * 停车或切换方向时先撤销PWM，再设置方向；方向引脚均在GPIOE。 */
    int16_t previous = wheel_feedback.pwm_permille[motor];
    if (pwm == 0 || (previous > 0) != (pwm > 0) || (previous < 0) != (pwm < 0)) {
        __HAL_TIM_SET_COMPARE(&htim2, channel, 0);
        HAL_GPIO_WritePin(GPIOE, input1 | input2, GPIO_PIN_RESET);
        if (pwm > 0) HAL_GPIO_WritePin(GPIOE, input1, GPIO_PIN_SET);
        if (pwm < 0) HAL_GPIO_WritePin(GPIOE, input2, GPIO_PIN_SET);
    }
    uint32_t magnitude = (uint32_t)(pwm < 0 ? -pwm : pwm);
    uint32_t pulse = ((__HAL_TIM_GET_AUTORELOAD(&htim2) + 1U) * magnitude) / 1000U;
    __HAL_TIM_SET_COMPARE(&htim2, channel, pulse);
    wheel_feedback.pwm_permille[motor] = pwm;
}

void BSP_Wheel_Stop(void) {
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    Wheel_Set_Output(0, 0);
    Wheel_Set_Output(1, 0);
    wheel_feedback.running = false;
    wheel_feedback.continuous = false;
    __set_PRIMASK(mask);
}

HAL_StatusTypeDef BSP_Wheel_Init(void) {
    /* 测试接口要立即撤销PWM后再切方向，关闭CCR预装载避免等到下个周期才生效。 */
    __HAL_TIM_DISABLE_OCxPRELOAD(&htim2, TIM_CHANNEL_3);
    __HAL_TIM_DISABLE_OCxPRELOAD(&htim2, TIM_CHANNEL_4);
    BSP_Wheel_Stop();
    __HAL_TIM_SET_COUNTER(&htim3, 0);
    __HAL_TIM_SET_COUNTER(&htim4, 0);
    previous_counter[0] = previous_counter[1] = 0;
    if (HAL_TIM_Encoder_Start(&htim3, TIM_CHANNEL_ALL) != HAL_OK ||
        HAL_TIM_Encoder_Start(&htim4, TIM_CHANNEL_ALL) != HAL_OK ||
        HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_3) != HAL_OK ||
        HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_4) != HAL_OK) return HAL_ERROR;
    /* 暂停调试时冻结定时器；暂停前仍应先停止电机，PWM冻结不等于断电。 */
    __HAL_DBGMCU_FREEZE_TIM3();
    __HAL_DBGMCU_FREEZE_TIM4();
    __HAL_DBGMCU_FREEZE_TIM6();
    __HAL_TIM_SET_COUNTER(&htim6, 0);
    __HAL_TIM_CLEAR_FLAG(&htim6, TIM_FLAG_UPDATE);
    wheel_feedback.sample_time_ms = HAL_GetTick();
    if (HAL_TIM_Base_Start_IT(&htim6) != HAL_OK) return HAL_ERROR;
    wheel_feedback.ready = true;
    return HAL_OK;
}

static bool Wheel_Run_Output(int16_t motor_a_pwm, int16_t motor_b_pwm,
                             uint32_t duration_ms, bool continuous) {
    if (!wheel_feedback.ready ||
        motor_a_pwm < -WHEEL_TEST_MAX_PERMILLE || motor_a_pwm > WHEEL_TEST_MAX_PERMILLE ||
        motor_b_pwm < -WHEEL_TEST_MAX_PERMILLE || motor_b_pwm > WHEEL_TEST_MAX_PERMILLE) return false;
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    run_start_ms = HAL_GetTick();
    run_duration_ms = duration_ms;
    wheel_feedback.continuous = continuous;
    Wheel_Set_Output(0, motor_a_pwm);
    Wheel_Set_Output(1, motor_b_pwm);
    wheel_feedback.running = motor_a_pwm != 0 || motor_b_pwm != 0;
    __set_PRIMASK(mask);
    return true;
}

bool BSP_Wheel_Run(int16_t motor_a_pwm, int16_t motor_b_pwm, uint32_t duration_ms) {
    if (duration_ms == 0 || duration_ms > WHEEL_TEST_MAX_DURATION_MS) return false;
    return Wheel_Run_Output(motor_a_pwm, motor_b_pwm, duration_ms, false);
}

bool BSP_Wheel_Run_Continuous(int16_t motor_a_pwm, int16_t motor_b_pwm) {
    return Wheel_Run_Output(motor_a_pwm, motor_b_pwm, 0, true);
}

void BSP_Wheel_Sample_IRQHandler(void) {
    uint16_t current[2] = {(uint16_t)__HAL_TIM_GET_COUNTER(&htim3),
                           (uint16_t)__HAL_TIM_GET_COUNTER(&htim4)};
    uint32_t now = HAL_GetTick();
    for (uint8_t motor = 0; motor < 2; ++motor) {
        int32_t difference = Wheel_Encoder_Delta(current[motor], previous_counter[motor]);
        wheel_feedback.counter[motor] = current[motor];
        wheel_feedback.count_per_10ms[motor] = difference;
        wheel_feedback.total_count[motor] += difference;
        previous_counter[motor] = current[motor];
    }
    wheel_feedback.actual_interval_ms = now - wheel_feedback.sample_time_ms;
    wheel_feedback.sample_time_ms = now;
    ++wheel_feedback.sample_count;
    if (wheel_feedback.running && !wheel_feedback.continuous &&
        now - run_start_ms >= run_duration_ms) BSP_Wheel_Stop();
}

void BSP_Wheel_Get_Feedback(Wheel_Feedback_t *feedback) {
    if (!feedback) return;
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    *feedback = wheel_feedback;
    __set_PRIMASK(mask);
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *timer) {
    if (timer == &htim6) BSP_Wheel_Sample_IRQHandler();
}
