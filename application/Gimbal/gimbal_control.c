#include "gimbal_control.h"
#include "bsp_motor_uart.h"
#include <math.h>
#include <string.h>

Gimbal_Control_t gimbal_control[2];
typedef struct {
    uint8_t request, stop_attempts, query_failures;
    uint8_t startup_stage, home_setup_stage, fault_query_index;
    bool speed_due, in_deadband, jog_requested, home_triggered;
    float jog_rpm;
    uint32_t position_request_ms, flags_request_ms, speed_request_ms;
    uint32_t last_sample_ms, settled_ms, jog_start_ms, jog_duration_ms;
    uint32_t home_poll_ms, home_start_ms;
    uint32_t fault_query_ms; // 故障时限制查询频率，避免每次接收重启后立即重发
} Gimbal_Runtime_t;
static Gimbal_Runtime_t runtime[2];
static uint32_t startup_ms;
static const float ratios[2] = {GIMBAL_YAW_RATIO, GIMBAL_PITCH_RATIO};
static const float directions[2] = {GIMBAL_YAW_DIRECTION, GIMBAL_PITCH_DIRECTION};

static bool Gimbal_Active(const Gimbal_Control_t *axis) {
    return axis->state == GIMBAL_ENABLING || axis->state == GIMBAL_CHECKING ||
           axis->state == GIMBAL_ANGLE || axis->state == GIMBAL_JOG ||
           axis->state == GIMBAL_HOMING || axis->state == GIMBAL_HOME_SETTING;
}
bool Gimbal_Any_Active(void) {
    return Gimbal_Active(&gimbal_control[0]) || Gimbal_Active(&gimbal_control[1]);
}
bool Gimbal_Requires_Link(void) {
    for (uint8_t axis = 0; axis < 2; ++axis) {
        Gimbal_State_e state = gimbal_control[axis].state;
        if (state == GIMBAL_ENABLING || state == GIMBAL_CHECKING ||
            state == GIMBAL_ANGLE || state == GIMBAL_JOG) return true;
    }
    return false;
}
bool Gimbal_All_Stopped_Confirmed(void) {
    return !Gimbal_Any_Active() && gimbal_control[0].stop_confirmed &&
           gimbal_control[1].stop_confirmed;
}
static const EMM_Motor_Feedback_t *Gimbal_Feedback(uint8_t axis) {
    return axis ? &emm_pitch_feedback : &emm_motor_feedback;
}
static bool Gimbal_Fresh(uint8_t axis) {
    const EMM_Motor_Feedback_t *feedback = Gimbal_Feedback(axis);
    return feedback->position_valid &&
           HAL_GetTick() - feedback->position_update_time_ms <= GIMBAL_POSITION_TIMEOUT_MS;
}
static bool Gimbal_Submit(uint8_t axis, EMM_Motor_Result_e result, uint8_t function) {
    if (result == EMM_OK) { runtime[axis].request = function; return true; }
    return false;
}
/* 停止抢占普通事务。失败最多重试3次；不能把HAL发送成功当成电机已停止。 */
void Gimbal_Stop(uint8_t axis) {
    if (axis >= 2) return;
    Gimbal_Control_t *control = &gimbal_control[axis];
    Gimbal_Runtime_t *run = &runtime[axis];
    PID_Clear(&control->angle_pid);
    control->output_speed_rpm = 0;
    control->command_speed_rpm = 0;
    control->reached = false;
    control->stop_confirmed = false;
    control->state = GIMBAL_STOPPING;
    run->speed_due = run->in_deadband = false;
    run->stop_attempts = 1;
    run->startup_stage = 5U; // 显式停止后不在本次上电中继续自动回零
    run->home_setup_stage = 0U;
    run->request = 0;
    EMM_Motor_Select(axis);
    if (!control->uart_ready || !Gimbal_Submit(axis, EMM_Motor_Stop(), 0xFE)) {
        control->fault = GIMBAL_FAULT_UART;
        control->state = GIMBAL_FAULT;
    }
}
void Gimbal_Stop_All(void) { Gimbal_Stop(0); Gimbal_Stop(1); EMM_Motor_Select(0); }
static void Gimbal_Fail(uint8_t axis, Gimbal_Fault_e fault) {
    Gimbal_Stop(axis);
    gimbal_control[axis].fault = fault;
}
void Gimbal_Link_Lost(void) {
    for (uint8_t axis = 0; axis < 2; ++axis)
        if (gimbal_control[axis].state == GIMBAL_JOG ||
            gimbal_control[axis].state == GIMBAL_ANGLE ||
            gimbal_control[axis].state == GIMBAL_ENABLING ||
            gimbal_control[axis].state == GIMBAL_CHECKING)
            Gimbal_Fail(axis, GIMBAL_FAULT_LINK);
}

void Gimbal_Init(bool yaw_ready, bool pitch_ready) {
    memset(gimbal_control, 0, sizeof gimbal_control);
    memset(runtime, 0, sizeof runtime);
    startup_ms = HAL_GetTick();
    for (uint8_t axis = 0; axis < 2; ++axis) {
        Gimbal_Control_t *control = &gimbal_control[axis];
        control->uart_ready = axis ? pitch_ready : yaw_ready;
        control->settings = (Gimbal_Settings_t){axis ? GIMBAL_PITCH_KP : GIMBAL_YAW_KP,
            axis ? GIMBAL_PITCH_KI : GIMBAL_YAW_KI, axis ? GIMBAL_PITCH_KD : GIMBAL_YAW_KD,
            GIMBAL_MAX_SPEED_RPM, axis ? GIMBAL_PITCH_DEADBAND_DEG : GIMBAL_YAW_DEADBAND_DEG,
            axis ? GIMBAL_PITCH_MIN_ANGLE_DEG : GIMBAL_YAW_MIN_ANGLE_DEG,
            axis ? GIMBAL_PITCH_MAX_ANGLE_DEG : GIMBAL_YAW_MAX_ANGLE_DEG};
        PID_Init(&control->angle_pid, control->settings.kp, control->settings.ki,
                 control->settings.kd, control->settings.max_speed_rpm, GIMBAL_INTEGRAL_LIMIT_RPM);
    }
}
bool Gimbal_Configure(uint8_t axis, const Gimbal_Settings_t *settings) {
    if (axis >= 2 || !settings || Gimbal_Active(&gimbal_control[axis]) ||
        gimbal_control[axis].state == GIMBAL_STOPPING) return false;
    if (!isfinite(settings->kp) || !isfinite(settings->ki) || !isfinite(settings->kd) ||
        !isfinite(settings->max_speed_rpm) || !isfinite(settings->deadband_deg) ||
        !isfinite(settings->minimum_angle_deg) || !isfinite(settings->maximum_angle_deg) ||
        settings->kp < 0 || settings->kp > 20 || settings->ki < 0 || settings->ki > 10 ||
        settings->kd < 0 || settings->kd > 10 || settings->max_speed_rpm < 1 ||
        settings->max_speed_rpm > 30 || settings->deadband_deg < 0.1f || settings->deadband_deg > 5 ||
        settings->minimum_angle_deg < -3600 || settings->maximum_angle_deg > 3600 ||
        settings->minimum_angle_deg >= 0 || settings->maximum_angle_deg <= 0) return false;
    Gimbal_Control_t *control = &gimbal_control[axis];
    control->settings = *settings;
    PID_Init(&control->angle_pid, settings->kp, settings->ki, settings->kd,
             settings->max_speed_rpm, GIMBAL_INTEGRAL_LIMIT_RPM);
    return true;
}
bool Gimbal_Zero_Current(uint8_t axis) {
    if (axis >= 2 || Gimbal_Active(&gimbal_control[axis]) ||
        !gimbal_control[axis].stop_confirmed || !Gimbal_Fresh(axis)) return false;
    Gimbal_Control_t *control = &gimbal_control[axis];
    control->zero_motor_deg = Gimbal_Feedback(axis)->position_deg;
    control->zero_ready = true;
    control->actual_angle_deg = control->target_angle_deg = control->angle_error_deg = 0;
    PID_Clear(&control->angle_pid);
    return true;
}
bool Gimbal_Set_Mechanical_Home(uint8_t axis) {
    if (axis >= 2) return false;
    Gimbal_Control_t *control = &gimbal_control[axis];
    Gimbal_Runtime_t *run = &runtime[axis];
    const EMM_Motor_Feedback_t *feedback = Gimbal_Feedback(axis);
    if (!control->uart_ready || !control->stop_confirmed || !Gimbal_Fresh(axis) ||
        Gimbal_Active(control) || run->request || feedback->pending_function != 0 ||
        !feedback->flags_valid || HAL_GetTick() - feedback->status_update_time_ms > GIMBAL_FLAGS_TIMEOUT_MS ||
        feedback->stalled || feedback->protection) return false;
    control->zero_motor_deg = feedback->position_deg;
    control->zero_ready = true;
    control->actual_angle_deg = control->target_angle_deg = control->angle_error_deg = 0;
    control->mechanical_home_saved = false;
    control->fault = GIMBAL_FAULT_NONE;
    control->state = GIMBAL_HOME_SETTING;
    run->home_setup_stage = 1U;
    EMM_Motor_Select(axis);
    if (!Gimbal_Submit(axis, EMM_Motor_Set_Single_Turn_Origin(true), 0x93)) {
        run->home_setup_stage = 0U;
        control->state = GIMBAL_FAULT;
        control->fault = GIMBAL_FAULT_UART;
        return false;
    }
    return true;
}
static bool Gimbal_Start(uint8_t axis, float target, float rpm, uint32_t duration) {
    if (axis >= 2 || !isfinite(target) || !isfinite(rpm)) return false;
    Gimbal_Control_t *control = &gimbal_control[axis];
    const EMM_Motor_Feedback_t *feedback = Gimbal_Feedback(axis);
    if (!control->uart_ready || !control->zero_ready || !Gimbal_Fresh(axis) ||
        control->state == GIMBAL_STOPPING || control->state == GIMBAL_ENABLING ||
        control->state == GIMBAL_CHECKING || !feedback->flags_valid ||
        HAL_GetTick() - feedback->status_update_time_ms > GIMBAL_FLAGS_TIMEOUT_MS ||
        feedback->stalled || feedback->protection || target < control->settings.minimum_angle_deg ||
        target > control->settings.maximum_angle_deg ||
        control->actual_angle_deg < control->settings.minimum_angle_deg ||
        control->actual_angle_deg > control->settings.maximum_angle_deg) return false;
    if (duration && (duration > 10000 || duration < 100 || fabsf(rpm) < 1 ||
        fabsf(rpm) > fminf(5.0f, control->settings.max_speed_rpm))) return false;
    Gimbal_Runtime_t *run = &runtime[axis];
    run->jog_requested = duration != 0;
    run->jog_rpm = rpm;
    run->jog_duration_ms = duration;
    run->in_deadband = false;
    run->speed_due = false;
    control->target_angle_deg = target;
    control->fault = GIMBAL_FAULT_NONE;
    control->reached = false;
    control->stop_confirmed = false;
    PID_Clear(&control->angle_pid);
    control->state = GIMBAL_ENABLING;
    return true;
}
bool Gimbal_Set_Target_Angle(uint8_t axis, float angle_deg) {
    return Gimbal_Start(axis, angle_deg, 0, 0);
}
bool Gimbal_Move_Relative(uint8_t axis, float delta_deg) {
    if (axis >= 2 || !isfinite(delta_deg) || !Gimbal_Fresh(axis)) return false;
    float current = (Gimbal_Feedback(axis)->position_deg - gimbal_control[axis].zero_motor_deg) *
                    directions[axis] / ratios[axis];
    return Gimbal_Set_Target_Angle(axis, current + delta_deg);
}
bool Gimbal_Jog(uint8_t axis, float rpm, uint32_t duration_ms) {
    if (axis >= 2 || !duration_ms) return false;
    return Gimbal_Start(axis, gimbal_control[axis].actual_angle_deg, rpm, duration_ms);
}
static void Gimbal_Update_Position(uint8_t axis, uint32_t now) {
    Gimbal_Control_t *control = &gimbal_control[axis];
    Gimbal_Runtime_t *run = &runtime[axis];
    const EMM_Motor_Feedback_t *feedback = Gimbal_Feedback(axis);
    if (!control->zero_ready && !control->stop_confirmed) return;
    if (!control->zero_ready) {
        control->zero_motor_deg = feedback->position_deg;
        control->zero_ready = true;
    }
    control->actual_angle_deg = (feedback->position_deg - control->zero_motor_deg) *
                                directions[axis] / ratios[axis];
    control->sample_interval_ms = now - run->last_sample_ms;
    run->last_sample_ms = now;
    ++control->sample_count;
    control->angle_error_deg = control->target_angle_deg - control->actual_angle_deg;
    if (control->state != GIMBAL_ANGLE && control->state != GIMBAL_JOG) return;
    if (control->actual_angle_deg < control->settings.minimum_angle_deg ||
        control->actual_angle_deg > control->settings.maximum_angle_deg) {
        Gimbal_Fail(axis, GIMBAL_FAULT_LIMIT); return;
    }
    if (control->state == GIMBAL_JOG) {
        control->output_speed_rpm = run->jog_rpm;
        /* 限时慢转同时检查预测的下一采样位移，避免主动越过软件限位。 */
        float next_angle = control->actual_angle_deg + run->jog_rpm * 6.0f / ratios[axis] * 0.1f;
        if (next_angle < control->settings.minimum_angle_deg || next_angle > control->settings.maximum_angle_deg) {
            Gimbal_Stop(axis); return;
        }
    } else {
        float error = fabsf(control->angle_error_deg);
        if (run->in_deadband && error > control->settings.deadband_deg * 2) run->in_deadband = false;
        if (!run->in_deadband && error <= control->settings.deadband_deg) {
            run->in_deadband = true;
            run->settled_ms = now;
        }
        control->reached = run->in_deadband && now - run->settled_ms >= 150U;
        if (run->in_deadband) {
            PID_Clear(&control->angle_pid);
            control->output_speed_rpm = 0;
        } else {
            float dt = control->angle_pid.initialized ? control->sample_interval_ms * 0.001f : 0.02f;
            control->output_speed_rpm = PID_Calculate_Bounded(&control->angle_pid,
                control->actual_angle_deg, control->target_angle_deg, dt,
                -control->settings.max_speed_rpm, control->settings.max_speed_rpm, 0);
        }
    }
    /* 协议速度为整数RPM。非零且不足1RPM时用1RPM逼近，配合到位滞回避免截断停滞。 */
    float output = control->output_speed_rpm;
    int speed = (int)lroundf(output);
    if (!speed && fabsf(output) > 0.0001f) speed = output > 0 ? 1 : -1;
    int limit = (int)floorf(control->settings.max_speed_rpm);
    if (speed > limit) speed = limit;
    if (speed < -limit) speed = -limit;
    control->command_speed_rpm = (int16_t)speed;
    run->speed_due = true;
}

static void Gimbal_Axis_Task(uint8_t axis, uint32_t now) {
    Gimbal_Control_t *control = &gimbal_control[axis];
    Gimbal_Runtime_t *run = &runtime[axis];
    if (!control->uart_ready) return;
    EMM_Motor_Select(axis);
    EMM_Motor_Task();
    now = HAL_GetTick(); // 解析可能跨毫秒，必须使用更新后的时间计算年龄
    const EMM_Motor_Feedback_t *feedback = Gimbal_Feedback(axis);
    control->position_age_ms = feedback->position_valid ? now - feedback->position_update_time_ms : UINT32_MAX;
    control->position_fresh = Gimbal_Fresh(axis);
    control->actual_speed_rpm = feedback->speed_rpm * directions[axis];
    if (run->request && !EMM_Motor_Busy()) {
        uint8_t request = run->request;
        run->request = 0;
        bool ok = feedback->last_function == request && feedback->reply == EMM_REPLY_OK;
        bool query = request == 0x36 || request == 0x35 || request == 0x3A;
        bool retry_query = false;
        if (query) {
            if (ok) run->query_failures = 0;
            else {
                ++run->query_failures;
                /* 仅允许正常角度/慢转状态的一次瞬态查询失败；反馈过期保护仍在下面执行。 */
                retry_query = run->query_failures == 1 && control->position_fresh &&
                    (control->state == GIMBAL_ANGLE || control->state == GIMBAL_JOG);
                if (request == 0x36) run->position_request_ms = now - GIMBAL_PERIOD_MS;
                if (request == 0x35) run->speed_request_ms = now - 200U;
                if (request == 0x3A) run->flags_request_ms = now - 200U;
            }
        }
        if (request == 0xFE) {
            if (ok) {
                control->stop_confirmed = true;
                control->state = control->fault ? GIMBAL_FAULT : GIMBAL_STOPPED;
            } else if (run->stop_attempts < 3) {
                ++run->stop_attempts;
                if (!Gimbal_Submit(axis, EMM_Motor_Stop(), 0xFE)) control->state = GIMBAL_FAULT;
            } else {
                control->fault = GIMBAL_FAULT_REPLY;
                control->state = GIMBAL_FAULT;
            }
        } else if (!ok && !retry_query && (Gimbal_Active(control) || run->startup_stage == 1U ||
                           run->startup_stage == 2U || run->startup_stage == 3U ||
                           run->startup_stage == 6U)) {
            Gimbal_Fail(axis, GIMBAL_FAULT_REPLY); return;
        } else if (ok && request == 0x93 && run->home_setup_stage == 1U) {
            run->home_setup_stage = 2U;
            if (!Gimbal_Submit(axis, EMM_Motor_Read_Homing_Parameters(), 0x22)) {
                run->home_setup_stage = 0U; control->state = GIMBAL_FAULT;
                control->fault = GIMBAL_FAULT_UART; return;
            }
        } else if (ok && request == 0x22 && run->home_setup_stage == 2U) {
            if (!feedback->homing_parameters_valid) {
                Gimbal_Fail(axis, GIMBAL_FAULT_REPLY); return;
            }
            EMM_Homing_Parameters_t parameters = feedback->homing_parameters;
            parameters.mode = 0U;                 // 单圈就近回到手动记录的位置
            parameters.speed_rpm = GIMBAL_HOME_SPEED_RPM; // 低速回零，避免冲击云台机构
            parameters.timeout_ms = GIMBAL_HOME_DRIVER_TIMEOUT_MS;
            parameters.power_on_enabled = true;   // 下次驱动器上电自动回到该位置
            run->home_setup_stage = 3U;
            if (!Gimbal_Submit(axis, EMM_Motor_Set_Homing_Parameters(&parameters, true), 0x4C)) {
                run->home_setup_stage = 0U; control->state = GIMBAL_FAULT;
                control->fault = GIMBAL_FAULT_UART; return;
            }
        } else if (ok && request == 0x4C && run->home_setup_stage == 3U) {
            run->home_setup_stage = 4U;
            if (!Gimbal_Submit(axis, EMM_Motor_Read_Position(), 0x36)) {
                run->home_setup_stage = 0U; control->state = GIMBAL_FAULT;
                control->fault = GIMBAL_FAULT_UART; return;
            }
        } else if (ok && request == 0x36 && run->home_setup_stage == 4U) {
            run->home_setup_stage = 0U;
            control->mechanical_home_saved = true;
            /* 重新读取0x93命令执行后的编码器值，再以它为本次软件坐标零点。 */
            control->zero_motor_deg = feedback->position_deg;
            control->zero_ready = true;
            control->actual_angle_deg = control->target_angle_deg = control->angle_error_deg = 0.0f;
            control->position_fresh = true;
            control->position_age_ms = 0;
            control->state = GIMBAL_STOPPED;
            control->stop_confirmed = true;
            if (!Gimbal_Start(axis, 0.0f, 0.0f, 0U)) {
                Gimbal_Fail(axis, GIMBAL_FAULT_DRIVER); return;
            }
        } else if (ok && request == 0x22 && run->startup_stage == 1U) {
            if (!feedback->homing_parameters_valid) {
                Gimbal_Fail(axis, GIMBAL_FAULT_REPLY); return;
            }
            control->mechanical_home_saved = feedback->homing_parameters.power_on_enabled;
            if (!control->mechanical_home_saved) {
                Gimbal_Stop(axis);
            } else {
                control->state = GIMBAL_HOMING;
                run->startup_stage = 2U;
                run->home_triggered = false;
                run->home_start_ms = now;
                run->home_poll_ms = now - GIMBAL_HOME_POLL_MS;
            }
        } else if (ok && request == 0x3B && run->startup_stage == 2U) {
            if (!feedback->homing_status_valid || (feedback->homing_status & 0x08U)) {
                Gimbal_Fail(axis, GIMBAL_FAULT_DRIVER); return;
            }
            if (feedback->homing_status & 0x04U) {
                run->home_poll_ms = now;
            } else {
                run->startup_stage = 3U;
                if (!Gimbal_Submit(axis, EMM_Motor_Read_Position(), 0x36)) {
                    Gimbal_Fail(axis, GIMBAL_FAULT_UART); return;
                }
            }
        } else if (ok && request == 0x36 && run->startup_stage == 3U) {
            /* 上电自动回零后位置应回到单圈原点附近；否则主动触发一次就近回零。 */
            if (fabsf(feedback->position_deg) > 0.5f) {
                if (run->home_triggered) {
                    Gimbal_Fail(axis, GIMBAL_FAULT_DRIVER); return;
                }
                run->startup_stage = 6U;
                if (!Gimbal_Submit(axis, EMM_Motor_Trigger_Homing(0U), 0x9A)) {
                    Gimbal_Fail(axis, GIMBAL_FAULT_UART); return;
                }
            } else {
                control->zero_motor_deg = feedback->position_deg;
                control->zero_ready = true;
                control->actual_angle_deg = control->target_angle_deg = control->angle_error_deg = 0;
                control->position_fresh = true;
                control->position_age_ms = 0;
                run->startup_stage = 7U;
                if (!Gimbal_Submit(axis, EMM_Motor_Read_Flags(), 0x3A)) {
                    Gimbal_Fail(axis, GIMBAL_FAULT_UART); return;
                }
            }
        } else if (ok && request == 0x9A && run->startup_stage == 6U) {
            control->state = GIMBAL_HOMING;
            run->startup_stage = 2U;
            run->home_triggered = true;
            run->home_start_ms = now;
            run->home_poll_ms = now - GIMBAL_HOME_POLL_MS;
        } else if (ok && request == 0x3A && run->startup_stage == 7U) {
            if (feedback->stalled || feedback->protection) {
                Gimbal_Fail(axis, GIMBAL_FAULT_DRIVER); return;
            }
            control->stop_confirmed = true;
            run->startup_stage = 5U;
            /* MCU复位时驱动器可能未掉电；显式使能闭环保持，而不依赖驱动器自保持。 */
            if (!Gimbal_Start(axis, 0.0f, 0.0f, 0U)) {
                Gimbal_Fail(axis, GIMBAL_FAULT_DRIVER); return;
            }
        } else if (ok && request == 0x36) {
            Gimbal_Update_Position(axis, now);
        } else if (ok && request == 0xF3 && control->state == GIMBAL_ENABLING) {
            control->state = GIMBAL_CHECKING;
        } else if (ok && request == 0x3A && control->state == GIMBAL_CHECKING) {
            if (!feedback->enabled || feedback->stalled || feedback->protection) {
                Gimbal_Fail(axis, GIMBAL_FAULT_DRIVER); return;
            }
            control->state = run->jog_requested ? GIMBAL_JOG : GIMBAL_ANGLE;
            run->jog_start_ms = now;
        }
    }
    if (run->startup_stage == 0U) {
        if (!Gimbal_Submit(axis, EMM_Motor_Read_Homing_Parameters(), 0x22)) {
            Gimbal_Fail(axis, GIMBAL_FAULT_UART); return;
        }
        run->startup_stage = 1U;
        return;
    }
    if (control->state == GIMBAL_HOME_SETTING) return;
    if (control->state == GIMBAL_HOMING) {
        if ((uint32_t)(now - run->home_start_ms) > GIMBAL_HOME_TIMEOUT_MS) {
            Gimbal_Fail(axis, GIMBAL_FAULT_DRIVER); return;
        }
        if (EMM_Motor_Busy() || run->request || now - run->home_poll_ms < GIMBAL_HOME_POLL_MS) return;
        run->home_poll_ms = now;
        if (!Gimbal_Submit(axis, EMM_Motor_Read_Homing_Status(), 0x3B))
            Gimbal_Fail(axis, GIMBAL_FAULT_UART);
        return;
    }
    if (Gimbal_Active(control)) {
        if (!control->position_fresh) { Gimbal_Fail(axis, GIMBAL_FAULT_POSITION); return; }
        if (feedback->stalled || feedback->protection ||
            now - feedback->status_update_time_ms > GIMBAL_FLAGS_TIMEOUT_MS ||
            ((control->state == GIMBAL_ANGLE || control->state == GIMBAL_JOG) && !feedback->enabled)) {
            Gimbal_Fail(axis, GIMBAL_FAULT_DRIVER); return;
        }
        if (control->state == GIMBAL_JOG && now - run->jog_start_ms >= run->jog_duration_ms) {
            Gimbal_Stop(axis); return;
        }
    }
    if (EMM_Motor_Busy() || run->request || control->state == GIMBAL_STOPPING) return;
    /* 故障只做低频诊断；STOP重试在前面处理，不受此节流影响。
     * 每50ms最多一条，顺序为状态、位置、速度、位置。
     * 正常回包时位置间隔100ms，留足200ms过期阈值的余量。
     * 旧版三项各100ms轮询导致位置每300ms才刷新，通信恢复后仍会间歇拒绝启动。 */
    if (control->state == GIMBAL_FAULT) {
        if (now - run->fault_query_ms < GIMBAL_FAULT_QUERY_MS) return;
        run->fault_query_ms = now;
        EMM_Motor_Result_e query_result;
        uint8_t query_function;
        if (run->fault_query_index == 0) {
            query_result = EMM_Motor_Read_Flags(); query_function = 0x3A;
            run->flags_request_ms = now;
        } else if (run->fault_query_index == 2) {
            query_result = EMM_Motor_Read_Speed(); query_function = 0x35;
            run->speed_request_ms = now;
        } else {
            query_result = EMM_Motor_Read_Position(); query_function = 0x36;
            run->position_request_ms = now;
        }
        run->fault_query_index = (uint8_t)((run->fault_query_index + 1U) % 4U);
        Gimbal_Submit(axis, query_result, query_function);
        return;
    }
    EMM_Motor_Result_e result;
    uint8_t function;
    if (control->state == GIMBAL_ENABLING) {
        result = EMM_Motor_Enable(true); function = 0xF3;
    } else if (control->state == GIMBAL_CHECKING) {
        result = EMM_Motor_Read_Flags(); function = 0x3A;
        run->flags_request_ms = now;
    } else if (run->speed_due && Gimbal_Active(control)) {
        result = EMM_Motor_Set_Speed((int16_t)(control->command_speed_rpm * directions[axis]), GIMBAL_ACCELERATION);
        function = 0xF6; run->speed_due = false;
    } else if (now - run->flags_request_ms >= 200U) {
        result = EMM_Motor_Read_Flags(); function = 0x3A; run->flags_request_ms = now;
    } else if (now - run->speed_request_ms >= 200U) {
        result = EMM_Motor_Read_Speed(); function = 0x35; run->speed_request_ms = now;
    } else if (now - run->position_request_ms >= GIMBAL_PERIOD_MS) {
        result = EMM_Motor_Read_Position(); function = 0x36; run->position_request_ms = now;
    } else return;
    if (!Gimbal_Submit(axis, result, function) && Gimbal_Active(control)) Gimbal_Fail(axis, GIMBAL_FAULT_UART);
}
void Gimbal_Task(void) {
    BSP_MotorUART_Task();
    uint32_t now = HAL_GetTick();
    if (now - startup_ms < GIMBAL_START_DELAY_MS) return;
    /* 先读取驱动器已保存的回零设置；若启用上电回零，等待回零完成后再开放控制。 */
    for (uint8_t axis = 0; axis < 2; ++axis) {
        Gimbal_Axis_Task(axis, now);
    }
    EMM_Motor_Select(0);
}
