#include "quintic.h"
#include <math.h>
#include <string.h>

/* 凸包性质：位置及一、二阶导数的全部控制点不越限，则整个连续曲线不越限。
 * 这比只抽查若干时间点保守，但不会漏掉采样点之间的峰值。 */
static bool Quintic_Allowed(const Quintic_t *c, float pmax, float vmax, float amax) {
    for (unsigned i = 0; i < 6; ++i)
        if (!isfinite(c->points[i]) || fabsf(c->points[i]) > pmax) return false;
    for (unsigned i = 0; i < 5; ++i)
        if (fabsf(5.0f * (c->points[i+1] - c->points[i]) / c->duration_s) > vmax) return false;
    for (unsigned i = 0; i < 4; ++i)
        if (fabsf(20.0f * (c->points[i+2] - 2*c->points[i+1] + c->points[i]) /
                  (c->duration_s*c->duration_s)) > amax) return false;
    return true;
}

static float Quintic_Bezier(float *points, unsigned count, float u) {
    for (unsigned n = count; n > 1; --n)
        for (unsigned i = 0; i < n-1; ++i)
            points[i] = (1-u)*points[i] + u*points[i+1];
    return points[0];
}

void Quintic_Reset(Quintic_t *curve) { memset(curve, 0, sizeof *curve); }

void Quintic_Advance(Quintic_t *curve, float dt_s) {
    if (!curve->active || !isfinite(dt_s) || dt_s <= 0) return;
    curve->elapsed_s += dt_s;
    if (curve->elapsed_s >= curve->duration_s) {
        curve->state = (Quintic_State_t){curve->target, 0, 0};
        curve->active = false;
        return;
    }
    float p[6], v[5], a[4];
    memcpy(p, curve->points, sizeof p);
    for (unsigned i = 0; i < 5; ++i)
        v[i] = 5*(p[i+1]-p[i])/curve->duration_s;
    for (unsigned i = 0; i < 4; ++i)
        a[i] = 4*(v[i+1]-v[i])/curve->duration_s;
    float u = curve->elapsed_s/curve->duration_s;
    curve->state.position = Quintic_Bezier(p,6,u);
    curve->state.velocity = Quintic_Bezier(v,5,u);
    curve->state.acceleration = Quintic_Bezier(a,4,u);
}

bool Quintic_Plan(Quintic_t *curve, float target, float minimum_duration_s,
                  float position_limit, float velocity_limit, float acceleration_limit) {
    if (!isfinite(target) || !isfinite(minimum_duration_s) || minimum_duration_s < .01f ||
        !isfinite(position_limit) || position_limit < 0 ||
        !isfinite(velocity_limit) || velocity_limit <= 0 ||
        !isfinite(acceleration_limit) || acceleration_limit <= 0) return false;
    target = fminf(position_limit, fmaxf(-position_limit,target));
    Quintic_State_t s = curve->state;
    /* 最多尝试16种时长；不可行时继续原先已验证的曲线，下次再尝试。
     * 不能以硬截断位置/速度的办法掩盖规划失败，那会破坏连续性。 */
    float duration = minimum_duration_s;
    for (unsigned attempt = 0; attempt < 16; ++attempt, duration *= 1.25f) {
        if (duration > 5.0f) break;
        Quintic_t candidate = {0};
        candidate.points[0] = s.position;
        candidate.points[1] = s.position+s.velocity*duration/5;
        candidate.points[2] = s.position+2*s.velocity*duration/5+s.acceleration*duration*duration/20;
        candidate.points[3] = candidate.points[4] = candidate.points[5] = target;
        candidate.duration_s = duration;
        candidate.target = target;
        candidate.state = s;
        candidate.active = true;
        if (Quintic_Allowed(&candidate,position_limit,velocity_limit,acceleration_limit)) {
            *curve = candidate;
            return true;
        }
    }
    return false;
}
