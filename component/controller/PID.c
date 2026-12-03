#include "PID.h"
#include <math.h>
#include <string.h>
/*********************************************************************************************************
 *                                              函数实现
 *********************************************************************************************************/
static float PID_Limit(float value, float limit) {
    if (value > limit) return limit;
    if (value < -limit) return -limit;
    return value;
}
void PID_Clear(PID_t *pid) {
    pid->target = pid->feedback = pid->error = pid->last_error = 0.0f;
    pid->proportional_output = pid->integral_output = pid->derivative_output = 0.0f;
    pid->output = 0.0f;
    pid->last_feedback = 0.0f;
    pid->initialized = 0;
}
void PID_Init(PID_t *pid, float kp, float ki, float kd, float max_output, float integral_limit) {
    memset(pid, 0, sizeof *pid);
    pid->kp = kp; pid->ki = ki; pid->kd = kd;
    pid->max_output = fabsf(max_output);
    pid->integral_limit = fabsf(integral_limit);
}
float PID_Calculate(PID_t *pid, float feedback, float target, float sample_time_s) {
    if (!isfinite(feedback) || !isfinite(target) || !isfinite(sample_time_s) || sample_time_s <= 0.0f) {
        PID_Clear(pid);
        return 0.0f;
    }
    pid->feedback = feedback;
    pid->target = target;
    pid->error = target - feedback;
    pid->proportional_output = pid->kp * pid->error;
    pid->derivative_output = pid->initialized ?
        pid->kd * (pid->error - pid->last_error) / sample_time_s : 0.0f;
    float integral_candidate = PID_Limit(pid->integral_output + pid->ki * pid->error * sample_time_s,
                                         pid->integral_limit);
    float output_candidate = pid->proportional_output + integral_candidate + pid->derivative_output;
    /* 输出饱和且误差使饱和加重时，停止累加积分；允许反向误差消除积分。 */
    if (fabsf(output_candidate) <= pid->max_output ||
        (output_candidate > pid->max_output && pid->error < 0.0f) ||
        (output_candidate < -pid->max_output && pid->error > 0.0f))
        pid->integral_output = integral_candidate;
    pid->output = PID_Limit(pid->proportional_output + pid->integral_output + pid->derivative_output,
                            pid->max_output);
    pid->last_error = pid->error;
    pid->initialized = 1;
    return pid->output;
}

float PID_Calculate_Bounded(PID_t *pid, float feedback, float target, float sample_time_s,
                            float minimum, float maximum, unsigned char freeze_integral) {
    if (!isfinite(feedback) || !isfinite(target) || !isfinite(sample_time_s) ||
        sample_time_s <= 0.0f || minimum > maximum) {
        PID_Clear(pid);
        return 0.0f;
    }
    pid->feedback = feedback;
    pid->target = target;
    pid->error = target - feedback;
    pid->proportional_output = pid->kp * pid->error;
    pid->derivative_output = pid->initialized ?
        -pid->kd * (feedback - pid->last_feedback) / sample_time_s : 0.0f;
    float candidate = PID_Limit(pid->integral_output + pid->ki * pid->error * sample_time_s,
                                pid->integral_limit);
    float sum = pid->proportional_output + candidate + pid->derivative_output;
    /* 达到上下限后，只允许能消除饱和的积分方向；同时限制积分本身的幅度。 */
    if (!freeze_integral && ((sum >= minimum && sum <= maximum) ||
        (sum > maximum && pid->error < 0.0f) || (sum < minimum && pid->error > 0.0f)))
        pid->integral_output = candidate;
    sum = pid->proportional_output + pid->integral_output + pid->derivative_output;
    pid->output = fminf(maximum, fmaxf(minimum, sum));
    pid->last_feedback = feedback;
    pid->last_error = pid->error;
    pid->initialized = 1;
    return pid->output;
}
