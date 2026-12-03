#ifndef QUINTIC_H
#define QUINTIC_H
#include <stdbool.h>

/* 五次Bezier与五次幂多项式等价，使用控制点可对整条曲线做保守限幅证明。 */
typedef struct {
    float position, velocity, acceleration;
} Quintic_State_t;
typedef struct {
    float points[6];
    float duration_s, elapsed_s, target;
    Quintic_State_t state;
    bool active;
} Quintic_t;
void Quintic_Reset(Quintic_t *curve);
void Quintic_Advance(Quintic_t *curve, float dt_s);
/* 失败时保留旧曲线；位置单位由调用者决定，速度/加速度以秒为时间单位。 */
bool Quintic_Plan(Quintic_t *curve, float target, float minimum_duration_s,
                  float position_limit, float velocity_limit, float acceleration_limit);
#endif
