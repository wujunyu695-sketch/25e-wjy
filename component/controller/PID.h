#ifndef PID_H
#define PID_H
/*********************************************************************************************************
 *                                              枚举与结构体定义
 *********************************************************************************************************/
/* 参照infantry的位置式PID组织方式，使用可读变量名和显式采样时间。 */
typedef struct {
    float kp, ki, kd;                         // 比例、积分、微分系数
    float target, feedback, error, last_error;
    float proportional_output, integral_output, derivative_output;
    float output, max_output, integral_limit;
    float last_feedback;                     // 有界PID使用测量微分，避免目标阶跃造成微分冲击
    unsigned char initialized;
} PID_t;
void PID_Init(PID_t *pid, float kp, float ki, float kd, float max_output, float integral_limit);
void PID_Clear(PID_t *pid);
/* sample_time_s为两次计算间隔，单位秒；返回值与max_output单位一致。 */
float PID_Calculate(PID_t *pid, float feedback, float target, float sample_time_s);
/* 底盘用：非对称输出限幅、条件积分、测量微分。freeze_integral用于外环受内环饱和约束。 */
float PID_Calculate_Bounded(PID_t *pid, float feedback, float target, float sample_time_s,
                            float minimum, float maximum, unsigned char freeze_integral);
#endif
