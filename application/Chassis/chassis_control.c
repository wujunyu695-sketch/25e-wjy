 #include "chassis_control.h"
#include "bsp_wheel.h"
#include "quintic.h"
#include "jy61p.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

Chassis_Control_t chassis_control;
static uint32_t boot_ms, last_angle_frame, last_angle_ms, zero_start_ms;
static uint32_t zero_frames, last_control_sample, last_control_ms;
static float previous_raw_yaw, unwrapped_yaw, zero_sum, zero_min, zero_max;
static bool have_yaw;
static Quintic_t heading_curve;
static uint32_t heading_update_ms, yaw_rate_update_ms;

static void Chassis_Reset_Trajectory(void) {
    Quintic_Reset(&heading_curve);
    heading_curve.state.position = chassis_control.yaw_deg;
    chassis_control.reference_yaw_deg = chassis_control.yaw_deg;
    chassis_control.heading_trajectory_active = false;
    heading_update_ms = HAL_GetTick();
}

static bool Chassis_Plan_Heading(float target) {
    Quintic_t candidate = heading_curve;
    if (!chassis_control.running) {
        Quintic_Reset(&candidate);
        candidate.state.position = chassis_control.yaw_deg;
    }
    float distance = fabsf(target - candidate.state.position);
    if (distance < 0.001f && fabsf(candidate.state.velocity) < 0.001f &&
        fabsf(candidate.state.acceleration) < 0.001f) {
        candidate.state = (Quintic_State_t){target, 0, 0};
        candidate.active = false;
        heading_curve = candidate;
        chassis_control.reference_yaw_deg = target;
        chassis_control.heading_trajectory_active = false;
        heading_update_ms = HAL_GetTick();
        return true;
    }
    float duration = fmaxf(CHASSIS_TURN_MIN_DURATION_S,
        chassis_control.turn_90_duration_s * sqrtf(distance / 90.0f));
    if (!Quintic_Plan(&candidate, target, duration, 36180.0f,
                     450.0f / chassis_control.turn_90_duration_s, 1800.0f / (chassis_control.turn_90_duration_s * chassis_control.turn_90_duration_s))) return false;
    heading_curve = candidate;
    chassis_control.reference_yaw_deg = candidate.state.position;
    chassis_control.heading_trajectory_active = candidate.active;
    heading_update_ms = HAL_GetTick();
    return true;
}

static float Chassis_Wrap_Angle(float angle) {
    angle = fmodf(angle + 180.0f, 360.0f);
    if (angle < 0.0f) angle += 360.0f;
    return angle - 180.0f;
}

static void Chassis_Reset_PID(void) {
    PID_Clear(&chassis_control.angle_pid);
    for (uint8_t i = 0; i < 2; ++i) PID_Clear(&chassis_control.speed_pid[i]);
    chassis_control.delta_speed = 0.0f;
    chassis_control.angle_saturated = false;
    chassis_control.speed_saturated[0] = chassis_control.speed_saturated[1] = false;
}

void Chassis_Control_Stop(Chassis_Fault_e fault) {
    BSP_Wheel_Stop();
    Chassis_Reset_Trajectory();
    chassis_control.running = false;
    chassis_control.fault = fault;
    chassis_control.ramp_speed = 0.0f;
    chassis_control.motion_speed = 0.0f;
    memset(chassis_control.speed_target, 0, sizeof chassis_control.speed_target);
    memset(chassis_control.pwm, 0, sizeof chassis_control.pwm);
    Chassis_Reset_PID();
}

bool Chassis_Control_Configure(const Chassis_Settings_t *s) {
    if (!s || chassis_control.running || wheel_feedback.running) return false;
    if (!isfinite(s->base_speed) || s->base_speed < 0 || s->base_speed > CHASSIS_MAX_SPEED ||
        !isfinite(s->target_yaw_deg) || fabsf(s->target_yaw_deg) > 36000) return false;
    float gains[] = {s->angle_kp, s->angle_ki, s->angle_kd, s->speed_kp, s->speed_ki, s->speed_kd, s->left_speed_kp, s->left_speed_ki, s->left_speed_kd};
    const float limits[] = {100, 20, 20, 10, 50, 1, 10, 50, 1};
    for (uint8_t i = 0; i < 9; ++i)
        if (!isfinite(gains[i]) || gains[i] < 0 || gains[i] > limits[i]) return false;
    chassis_control.settings = *s;
    Chassis_Reset_Trajectory();
    PID_Init(&chassis_control.angle_pid, s->angle_kp, s->angle_ki, s->angle_kd,
             CHASSIS_DELTA_SPEED_LIMIT, CHASSIS_DELTA_SPEED_LIMIT);
    for (uint8_t i = 0; i < 2; ++i)
        PID_Init(&chassis_control.speed_pid[i], i ? s->left_speed_kp : s->speed_kp, i ? s->left_speed_ki : s->speed_ki, i ? s->left_speed_kd : s->speed_kd,
                 CHASSIS_PWM_LIMIT, CHASSIS_SPEED_INTEGRAL_LIMIT);
    Chassis_Reset_PID();
    return true;
}

bool Chassis_Control_Zero(void) {
    if (chassis_control.running || wheel_feedback.running) return false;
    chassis_control.yaw_zero_ready = false;
    chassis_control.settings.target_yaw_deg = 0;
    zero_frames = 0;
    Chassis_Reset_Trajectory();
    Chassis_Reset_PID();
    return true;
}

void Chassis_Control_Init(void) {
    memset(&chassis_control, 0, sizeof chassis_control);
    chassis_control.turn_90_duration_s = CHASSIS_TURN_90_DURATION_S;
    chassis_control.mode = CHASSIS_HEADING_MODE;
    boot_ms = HAL_GetTick();
    have_yaw = false;
    yaw_rate_update_ms = 0;
    last_angle_frame = last_angle_ms = zero_frames = 0;
    last_control_sample = wheel_feedback.sample_count;
    Chassis_Control_Stop(CHASSIS_FAULT_NONE);
    Chassis_Settings_t defaults = {CHASSIS_BASE_SPEED_DEFAULT, 0,
        CHASSIS_ANGLE_KP, CHASSIS_ANGLE_KI, CHASSIS_ANGLE_KD,
        CHASSIS_SPEED_KP, CHASSIS_SPEED_KI, CHASSIS_SPEED_KD,
        CHASSIS_LEFT_SPEED_KP, CHASSIS_LEFT_SPEED_KI, CHASSIS_LEFT_SPEED_KD};
    Chassis_Control_Configure(&defaults);
}

/* 只处理新的姿态帧。角度展开可连续穿过±180°，上电零点不随转弯改变。 */
static bool Chassis_Update_Yaw(uint32_t now, const Wheel_Feedback_t *wheels) {
    chassis_control.imu_age_ms = now - jy61p_feedback.angle_update_ms;
    if (!jy61p_feedback.angle_valid || chassis_control.imu_age_ms > CHASSIS_IMU_MAX_AGE_MS) {
        zero_frames = 0;
        return false;
    }
    if (last_angle_frame == jy61p_feedback.angle_frame_count) return false;
    last_angle_frame = jy61p_feedback.angle_frame_count;
    float raw = jy61p_feedback.angle_deg[2] * CHASSIS_YAW_SIGN;
    if (!isfinite(raw)) return false;
    if (!have_yaw) { unwrapped_yaw = raw; have_yaw = true; }
    else unwrapped_yaw += Chassis_Wrap_Angle(raw - previous_raw_yaw);
    uint32_t yaw_interval = jy61p_feedback.angle_update_ms - yaw_rate_update_ms;
    chassis_control.yaw_rate_deg_s = yaw_rate_update_ms && yaw_interval && yaw_interval <= CHASSIS_IMU_MAX_AGE_MS
        ? Chassis_Wrap_Angle(raw - previous_raw_yaw) * 1000.0f / yaw_interval : 0.0f;
    yaw_rate_update_ms = jy61p_feedback.angle_update_ms;
    previous_raw_yaw = raw;
    if (!chassis_control.yaw_zero_ready) {
        if (now - boot_ms < CHASSIS_ZERO_SETTLE_MS || chassis_control.running || wheels->running ||
            now - wheels->sample_time_ms > 30U ||
            abs(wheels->count_per_10ms[0]) > 3 || abs(wheels->count_per_10ms[1]) > 3) {
            zero_frames = 0;
        } else {
            if (!zero_frames) {
                zero_min = zero_max = unwrapped_yaw;
                zero_sum = 0;
                zero_start_ms = now;
            }
            zero_min = fminf(zero_min, unwrapped_yaw);
            zero_max = fmaxf(zero_max, unwrapped_yaw);
            if (zero_max - zero_min > CHASSIS_ZERO_SPAN_DEG) zero_frames = 0;
            else {
                zero_sum += unwrapped_yaw;
                ++zero_frames;
                if (zero_frames >= CHASSIS_ZERO_MIN_FRAMES && now - zero_start_ms >= CHASSIS_ZERO_WINDOW_MS) {
                    chassis_control.yaw_zero_deg = zero_sum / zero_frames;
                    chassis_control.yaw_zero_ready = true;
                }
            }
        }
    }
    if (chassis_control.yaw_zero_ready)
        chassis_control.yaw_deg = unwrapped_yaw - chassis_control.yaw_zero_deg;
    return true;
}

bool Chassis_Control_Zero_Current(void) {
    if (chassis_control.running || wheel_feedback.running || !jy61p_feedback.angle_valid ||
        HAL_GetTick() - jy61p_feedback.angle_update_ms > CHASSIS_IMU_MAX_AGE_MS ||
        !isfinite(jy61p_feedback.angle_deg[2])) return false;
    Wheel_Feedback_t wheels;
    BSP_Wheel_Get_Feedback(&wheels);
    /* 将尚未处理的最新有效角度纳入展开值，避免拿上一次缓存角度设零。 */
    Chassis_Update_Yaw(HAL_GetTick(), &wheels);
    if (!have_yaw) return false;
    chassis_control.yaw_zero_deg = unwrapped_yaw;
    chassis_control.yaw_deg = chassis_control.yaw_error_deg = 0;
    chassis_control.settings.target_yaw_deg = 0;
    chassis_control.yaw_zero_ready = true;
    zero_frames = 0;
    last_angle_ms = 0;
    Chassis_Reset_Trajectory();
    Chassis_Reset_PID();
    return true;
}

bool Chassis_Control_Start(void) {
    if (chassis_control.running) return false;
    Wheel_Feedback_t wheels;
    BSP_Wheel_Get_Feedback(&wheels);
    if (!wheels.ready || wheels.running || HAL_GetTick() - wheels.sample_time_ms > 30U) return false;
    if (!chassis_control.yaw_zero_ready ||
        !jy61p_feedback.angle_valid || HAL_GetTick() - jy61p_feedback.angle_update_ms > CHASSIS_IMU_MAX_AGE_MS) return false;
    Chassis_Reset_Trajectory();
    float target = chassis_control.yaw_deg + Chassis_Wrap_Angle(chassis_control.settings.target_yaw_deg - chassis_control.yaw_deg);
    if (!Chassis_Plan_Heading(target)) return false;
    Chassis_Reset_PID();
    chassis_control.mode = CHASSIS_HEADING_MODE;
    chassis_control.fault = CHASSIS_FAULT_NONE;
    chassis_control.ramp_speed = 0;
    chassis_control.motion_speed = chassis_control.settings.base_speed;
    chassis_control.running = true;
    last_control_sample = wheels.sample_count;
    last_control_ms = wheels.sample_time_ms;
    last_angle_ms = 0;
    return true;
}

bool Chassis_Control_Set_Target(float target_deg) {
    if (!isfinite(target_deg) || fabsf(target_deg) > 36000 || !chassis_control.yaw_zero_ready ||
        !jy61p_feedback.angle_valid || HAL_GetTick() - jy61p_feedback.angle_update_ms > CHASSIS_IMU_MAX_AGE_MS)
        return false;
    float target = chassis_control.reference_yaw_deg + Chassis_Wrap_Angle(target_deg - chassis_control.reference_yaw_deg);
    if (!chassis_control.running)
        target = chassis_control.yaw_deg + Chassis_Wrap_Angle(target_deg - chassis_control.yaw_deg);
    if (!Chassis_Plan_Heading(target)) return false;
    chassis_control.settings.target_yaw_deg = target_deg;
    PID_Clear(&chassis_control.angle_pid); // 目标改变只清外环；保持内环已有的负载补偿积分
    chassis_control.delta_speed = 0;
    last_angle_ms = 0;
    return true;
}

bool Chassis_Control_Turn(float relative_deg) {
    if (!isfinite(relative_deg) || fabsf(relative_deg) > 180) return false;
    return Chassis_Control_Set_Target(chassis_control.yaw_deg + relative_deg);
}

bool Chassis_Control_Set_Motion(float speed, float target_deg) {
    if (!isfinite(speed) || speed < 0 || speed > CHASSIS_MAX_SPEED ||
        !isfinite(target_deg) || fabsf(target_deg) > 36000 || !chassis_control.running) return false;
    /* 循迹的连续纠偏已自行平滑；转弯期间不允许覆盖未完成的航向轨迹。 */
    if (heading_curve.active) {
        if (fabsf(Chassis_Wrap_Angle(target_deg - chassis_control.settings.target_yaw_deg)) > 0.001f)
            return false;
        chassis_control.motion_speed = speed;
        return true;
    }
    heading_curve.state = (Quintic_State_t){target_deg, 0, 0};
    chassis_control.reference_yaw_deg = target_deg;
    chassis_control.motion_speed = speed;
    chassis_control.settings.target_yaw_deg = target_deg;
    return true;
}

void Chassis_Control_Task(void) {
    uint32_t now = HAL_GetTick();
    Wheel_Feedback_t wheels;
    BSP_Wheel_Get_Feedback(&wheels);
    bool new_yaw = Chassis_Update_Yaw(now, &wheels);
    chassis_control.sample_count = wheels.sample_count;
    chassis_control.sample_interval_ms = wheels.actual_interval_ms;
    chassis_control.speed_feedback[0] = wheels.count_per_10ms[0] * CHASSIS_RIGHT_ENCODER_SIGN;
    chassis_control.speed_feedback[1] = wheels.count_per_10ms[1] * CHASSIS_LEFT_ENCODER_SIGN;
    if (chassis_control.running) {
        Quintic_Advance(&heading_curve, (now - heading_update_ms) * 0.001f);
        heading_update_ms = now;
        chassis_control.reference_yaw_deg = heading_curve.state.position;
        chassis_control.heading_trajectory_active = heading_curve.active;
    }
    chassis_control.yaw_error_deg = Chassis_Wrap_Angle(chassis_control.reference_yaw_deg - chassis_control.yaw_deg);
    if (!chassis_control.running) return;
    if (!jy61p_feedback.angle_valid ||
        chassis_control.imu_age_ms > CHASSIS_IMU_MAX_AGE_MS) {
        Chassis_Control_Stop(CHASSIS_FAULT_IMU);
        return;
    }
    if (now - wheels.sample_time_ms > 30U) { Chassis_Control_Stop(CHASSIS_FAULT_SAMPLE); return; }
    if (new_yaw) {
        float dt = last_angle_ms ? (jy61p_feedback.angle_update_ms - last_angle_ms) * 0.001f : 0.05f;
        last_angle_ms = jy61p_feedback.angle_update_ms;
        if (dt > 0 && dt <= 0.25f) {
            float limit = fminf(CHASSIS_DELTA_SPEED_LIMIT, fminf(chassis_control.ramp_speed,
                                CHASSIS_MAX_SPEED - chassis_control.ramp_speed));
            /* error=目标-实际，逆时针为正。正error应右轮快，因此Δv取PID输出的负值。 */
            chassis_control.delta_speed = -PID_Calculate_Bounded(&chassis_control.angle_pid,
                chassis_control.yaw_deg, chassis_control.yaw_deg + chassis_control.yaw_error_deg, dt,
                -limit, limit, chassis_control.speed_saturated[0] || chassis_control.speed_saturated[1]);
            chassis_control.angle_saturated = fabsf(chassis_control.delta_speed) >= limit && limit > 0;
        }
    }
    if (wheels.sample_count == last_control_sample) return;
    /* 丢过控制拍或调试暂停后不把异常dt送进PID，需人工重新启动。 */
    uint32_t interval = wheels.sample_time_ms - last_control_ms;
    if (wheels.sample_count - last_control_sample != 1U || interval < 5U || interval > 20U) {
        Chassis_Control_Stop(CHASSIS_FAULT_SAMPLE);
        return;
    }
    last_control_sample = wheels.sample_count;
    last_control_ms = wheels.sample_time_ms;
    float dt = interval * 0.001f;
    float step = CHASSIS_SPEED_RAMP_PER_SECOND * dt;
    /* 上下层共用同一速度环；升速、降速均按斜坡，防止切换转弯速度产生突变。 */
    if (chassis_control.ramp_speed < chassis_control.motion_speed)
        chassis_control.ramp_speed = fminf(chassis_control.motion_speed, chassis_control.ramp_speed + step);
    else chassis_control.ramp_speed = fmaxf(chassis_control.motion_speed, chassis_control.ramp_speed - step);
    float delta_limit = fminf(CHASSIS_DELTA_SPEED_LIMIT, fminf(chassis_control.ramp_speed,
                                CHASSIS_MAX_SPEED - chassis_control.ramp_speed));
    chassis_control.delta_speed = fminf(delta_limit, fmaxf(-delta_limit, chassis_control.delta_speed));
    chassis_control.speed_target[0] = chassis_control.ramp_speed - chassis_control.delta_speed;
    chassis_control.speed_target[1] = chassis_control.ramp_speed + chassis_control.delta_speed;
    for (uint8_t i = 0; i < 2; ++i) {
        if (chassis_control.speed_target[i] <= 0) {
            PID_Clear(&chassis_control.speed_pid[i]);
            chassis_control.pwm[i] = 0;
            chassis_control.speed_saturated[i] = false;
            continue;
        }
        float pwm = PID_Calculate_Bounded(&chassis_control.speed_pid[i], chassis_control.speed_feedback[i],
            chassis_control.speed_target[i], dt, 0, CHASSIS_PWM_LIMIT, false);
        chassis_control.pwm[i] = (int16_t)lroundf(pwm);
        chassis_control.speed_saturated[i] = pwm >= CHASSIS_PWM_LIMIT ||
            (pwm <= 0 && chassis_control.speed_pid[i].error < 0);
    }
    ++chassis_control.control_count;
    if (!BSP_Wheel_Run(chassis_control.pwm[0] * CHASSIS_RIGHT_OUTPUT_SIGN,
                       chassis_control.pwm[1] * CHASSIS_LEFT_OUTPUT_SIGN, CHASSIS_OUTPUT_LEASE_MS))
        Chassis_Control_Stop(CHASSIS_FAULT_OUTPUT);
}
