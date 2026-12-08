#include "line_track.h"
#include "chassis_control.h"
#include "grayscale.h"
#include "bsp_grayscale.h"
#include "bsp_wheel.h"
#include "quintic.h"
#include "jy61p.h"
#include <math.h>
#include <string.h>

/* 归一化灰度约定：黑=0、白=1000；L1在物理最左，L8在物理最右。 */
#define TRACK_POSITION_WEIGHT_STEP      1000.0f
#define TRACK_REPLAN_DEADBAND_DEG          0.20f
#define TRACK_CORRECTION_PERIOD_MS           10U
#define TRACK_REPLAN_PERIOD_MS               20U

Line_Track_t line_track;
static uint32_t last_frame, hold_since, lost_since, maneuver_since;
static bool holding, lost, turn_aligned, recover_wait_frame;
static uint32_t turn_aligned_since;
static int64_t start_count[2];

static Quintic_t correction_trajectory;
static uint32_t trajectory_update_ms, replan_ms, aligned_yaw_frame;

static float Track_Wrap(float angle) {
    angle = fmodf(angle + 180.0f, 360.0f);
    return (angle < 0 ? angle + 360.0f : angle) - 180.0f;
}

static void Track_Clear_Correction(void) {
    Quintic_Reset(&correction_trajectory);
    line_track.line_position = 0.0f;
    line_track.correction_target_deg = 0.0f;
    line_track.correction_deg = 0.0f;
    line_track.correction_rate_deg_s = 0.0f;
    line_track.correction_accel_deg_s2 = 0.0f;
    line_track.line_position_valid = false;
    trajectory_update_ms = replan_ms = HAL_GetTick();
}

static void Track_Read_Gray(uint32_t now) {
    line_track.gray_valid = grayscale.valid && grayscale.calibrated && grayscale_raw.valid &&
        grayscale.frame_count == grayscale_raw.frame_count &&
        now - grayscale_raw.update_time_ms <= TRACK_GRAY_MAX_AGE_MS;
    uint8_t raw_mask = grayscale.black_mask;
    line_track.mask = 0;
    for (uint8_t i = 0; i < 8; ++i)
        if (raw_mask & (1U << (line_track.settings.reverse ? 7U - i : i)))
            line_track.mask |= (uint8_t)(1U << i);
    line_track.matches = 0;
    line_track.line_position_valid = false;
    line_track.line_position = 0.0f;
    if (!line_track.gray_valid) return;

    for (uint8_t i = 0; i < TRACK_RULE_COUNT; ++i) {
        Track_Rule_t rule = line_track.settings.rules[i];
        if (rule.care && (line_track.mask & rule.care) == rule.black)
            line_track.matches |= (uint8_t)(1U << i);
    }

    /* 用“黑度”而非二值黑白计算加权中心，保留灰度强弱信息。 */
    uint32_t signal_sum = 0;
    int32_t weighted_sum = 0;
    uint8_t black_count = 0, groups = 0;
    uint16_t strongest = 0;
    for (uint8_t i = 0; i < 8; ++i) {
        uint8_t source = line_track.settings.reverse ? (uint8_t)(7U - i) : i;
        uint16_t darkness = (uint16_t)(1000U - grayscale.normalized[source]);
        int16_t position = (int16_t)((int16_t)i * (int16_t)TRACK_POSITION_WEIGHT_STEP - 3500);
        if (darkness > strongest) strongest = darkness;
        signal_sum += darkness;
        weighted_sum += (int32_t)darkness * position;
        if (line_track.mask & (1U << i)) {
            ++black_count;
            if (i == 0 || !(line_track.mask & (1U << (i-1)))) ++groups;
        }
    }
    /* 全白时拒绝噪声；大面积全黑时也不把交叉线误判为居中普通线。 */
    if (signal_sum >= line_track.settings.line_signal_min && strongest >= 500U &&
        black_count > 0U && black_count < 7U && groups == 1U) {
        line_track.line_position = (float)weighted_sum / (float)signal_sum;
        line_track.line_position_valid = true;
    }
}

static void Track_Enter(Track_State_e state) {
    Track_State_e previous_state = line_track.state;
    line_track.state = state;
    line_track.state_since_ms = HAL_GetTick();
    line_track.held_ms = 0;
    holding = lost = false;
    if (state == TRACK_TURN) {
        turn_aligned = false;
        aligned_yaw_frame = jy61p_feedback.angle_frame_count;
        turn_aligned_since = 0;
        line_track.turn_aligned_ms = 0;
    }
    if (state == TRACK_TURN || (state == TRACK_RECOVER && previous_state == TRACK_TURN) ||
        state == TRACK_STOPPED || state == TRACK_FAULT)
        Track_Clear_Correction();
    recover_wait_frame = state == TRACK_RECOVER && previous_state == TRACK_TURN;
    Wheel_Feedback_t wheels;
    BSP_Wheel_Get_Feedback(&wheels);
    start_count[0] = wheels.total_count[0];
    start_count[1] = wheels.total_count[1];
    line_track.travel_counts = 0;
}

/* 只在新的完整灰度帧检查循迹规则，避免同一帧被重复计成连续命中。 */
static bool Track_Held(bool condition, uint32_t duration, uint32_t now) {
    if (!condition) { holding = false; line_track.held_ms = 0; return false; }
    if (!holding) { hold_since = now; holding = true; }
    line_track.held_ms = now - hold_since;
    return line_track.held_ms >= duration;
}

static void Track_Fail(Track_Error_e error) {
    line_track.active = line_track.armed = false;
    line_track.error = error;
    Track_Enter(TRACK_FAULT);
    Chassis_Control_Stop(CHASSIS_FAULT_TRACK);
}

/* 目标被底盘拒绝时立即停止，不能沿用上一阶段的速度和角度继续行驶。 */
static bool Track_Set_Motion(float speed, float heading) {
    if (Chassis_Control_Set_Motion(speed, heading)) return true;
    Track_Fail(TRACK_ERROR_CHASSIS);
    return false;
}

void Line_Track_Stop(void) {
    line_track.active = line_track.armed = false;
    line_track.error = TRACK_ERROR_NONE;
    Track_Enter(TRACK_STOPPED);
    Chassis_Control_Stop(CHASSIS_FAULT_NONE);
}

/* 只平滑灰度纠偏角；本段基准航向、转弯目标和原速度环保持原来的职责。 */
static float Track_Update_Correction(uint32_t now) {
    uint32_t elapsed_ms = now - trajectory_update_ms;
    if (elapsed_ms < TRACK_CORRECTION_PERIOD_MS) return line_track.correction_deg;
    trajectory_update_ms = now;
    Quintic_Advance(&correction_trajectory, elapsed_ms / 1000.0f);
    float target = 0.0f;
    if (line_track.line_position_valid) {
        float magnitude = fabsf(line_track.line_position);
        float deadband = line_track.settings.line_center_deadband;
        /* 死区外按可调灵敏度换算角度，最终限制在最大纠偏角内。 */
        if (magnitude > deadband) {
            float angle = (magnitude - deadband) *
                (float)line_track.settings.correction_gain_mdeg_per_1000 / 1000000.0f;
            if (angle > line_track.settings.correction_deg) angle = line_track.settings.correction_deg;
            target = -copysignf(angle, line_track.line_position);
        }
    }
    line_track.correction_target_deg = target;
    bool changed = fabsf(target-correction_trajectory.target) >= TRACK_REPLAN_DEADBAND_DEG;
    bool unfinished = !correction_trajectory.active &&
        fabsf(target-correction_trajectory.state.position) > .001f;
    if ((changed || unfinished) && now-replan_ms >= TRACK_REPLAN_PERIOD_MS) {
        replan_ms = now;
        if (!Quintic_Plan(&correction_trajectory,target,line_track.settings.correction_plan_ms/1000.0f,
                         line_track.settings.correction_deg,
                         line_track.settings.correction_rate_limit_deg_s,
                         line_track.settings.correction_accel_limit_deg_s2))
            ++line_track.replan_deferred_count; // 继续旧的有界曲线，不能把导数强行归零
    }
    line_track.correction_deg = correction_trajectory.state.position;
    line_track.correction_rate_deg_s = correction_trajectory.state.velocity;
    line_track.correction_accel_deg_s2 = correction_trajectory.state.acceleration;
    return line_track.correction_deg;
}

bool Line_Track_Configure(const int32_t v[TRACK_VALUE_COUNT]) {
    if (!v || line_track.active || chassis_control.running || wheel_feedback.running) return false;
    const int32_t minimum[TRACK_VALUE_COUNT] =
        {0,0,1,1,0,20,50,100,100,1000,500,0,45000,0,0,0,0,0,0,0,0,0,0,0,
         50,500,0,100,100,100,0};
    const int32_t maximum[TRACK_VALUE_COUNT] =
        {1,1,500,500,100000,2000,3000,5000,5000,30000,15000,15000,135000,
         255,255,255,255,255,255,255,255,255,255,100000,3000,8000,1500,180000,720000,3000,15000};
    for (uint8_t i = 0; i < TRACK_VALUE_COUNT; ++i)
        if (v[i] < minimum[i] || v[i] > maximum[i]) return false;
    if (v[3] > v[2] || v[9] <= v[6] + v[7] + v[24]) return false;
    Track_Settings_t next = {0};
    next.reverse = v[0]; next.mapping_confirmed = v[1];
    next.cruise_speed = (uint16_t)v[2]; next.turn_speed = (uint16_t)v[3];
    next.approach_counts = (uint32_t)v[4]; next.confirm_ms = (uint32_t)v[5];
    next.settle_ms = (uint32_t)v[6]; next.rearm_ms = (uint32_t)v[7];
    next.lost_ms = (uint32_t)v[8]; next.timeout_ms = (uint32_t)v[9];
    next.tolerance_deg = v[10] / 1000.0f; next.correction_deg = v[11] / 1000.0f;
    next.turn_deg = v[12] / 1000.0f; next.rearm_counts = (uint32_t)v[23];
    next.turn_stable_ms = (uint32_t)v[24];
    next.line_signal_min = (uint16_t)v[25];
    next.line_center_deadband = (uint16_t)v[26];
    next.correction_rate_limit_deg_s = v[27] / 1000.0f;
    next.correction_accel_limit_deg_s2 = v[28] / 1000.0f;
    next.correction_plan_ms = (uint16_t)v[29];
    next.correction_gain_mdeg_per_1000 = (uint16_t)v[30];
    for (uint8_t i = 0; i < TRACK_RULE_COUNT; ++i) {
        uint8_t care = (uint8_t)v[13 + i * 2], black = (uint8_t)v[14 + i * 2];
        if ((black & ~care) || (!black && care) || (i < 3 && !care)) return false;
        next.rules[i] = (Track_Rule_t){care, black};
    }
    for (uint8_t i = 1; i <= 3; i += 2) {
        Track_Rule_t a = next.rules[i], b = next.rules[i + 1];
        if (a.care && b.care && !((a.black ^ b.black) & a.care & b.care)) return false;
    }
    line_track.settings = next;
    return true;
}

void Line_Track_Get_Values(int32_t v[TRACK_VALUE_COUNT]) {
    Track_Settings_t *s = &line_track.settings;
    int32_t values[TRACK_VALUE_COUNT] = {s->reverse,s->mapping_confirmed,s->cruise_speed,s->turn_speed,
        (int32_t)s->approach_counts,(int32_t)s->confirm_ms,(int32_t)s->settle_ms,(int32_t)s->rearm_ms,
        (int32_t)s->lost_ms,(int32_t)s->timeout_ms,(int32_t)lroundf(s->tolerance_deg*1000),
        (int32_t)lroundf(s->correction_deg*1000),(int32_t)lroundf(s->turn_deg*1000)};
    for (uint8_t i = 0; i < TRACK_RULE_COUNT; ++i) {
        values[13+i*2] = s->rules[i].care; values[14+i*2] = s->rules[i].black;
    }
    values[23] = (int32_t)s->rearm_counts;
    values[24] = (int32_t)s->turn_stable_ms;
    values[25] = (int32_t)s->line_signal_min;
    values[26] = (int32_t)s->line_center_deadband;
    values[27] = (int32_t)lroundf(s->correction_rate_limit_deg_s*1000);
    values[28] = (int32_t)lroundf(s->correction_accel_limit_deg_s2*1000);
    values[29] = (int32_t)s->correction_plan_ms;
    values[30] = (int32_t)s->correction_gain_mdeg_per_1000;
    memcpy(v, values, sizeof values);
}

void Line_Track_Init(void) {
    memset(&line_track, 0, sizeof line_track);
    const int32_t defaults[TRACK_VALUE_COUNT] = {0,0,100,40,0,80,150,300,400,8000,
        TRACK_DEFAULT_TOLERANCE_MDEG,TRACK_DEFAULT_CORRECTION_MDEG,90000,
        255,24,239,15,247,240,231,6,231,96,0,TRACK_DEFAULT_TURN_STABLE_MS,
        TRACK_DEFAULT_LINE_SIGNAL_MIN,TRACK_DEFAULT_CENTER_DEADBAND,
        TRACK_DEFAULT_RATE_MDEG_S,TRACK_DEFAULT_ACCEL_MDEG_S2,TRACK_DEFAULT_PLAN_MS,1000};
    Line_Track_Configure(defaults);
    last_frame = grayscale.frame_count;
    Track_Enter(TRACK_STOPPED);
}

bool Line_Track_Start(void) {
    Track_Read_Gray(HAL_GetTick());
    if (line_track.active || !line_track.settings.mapping_confirmed || !line_track.gray_valid ||
        !(line_track.matches & (1U << TRACK_CENTER)) ||
        (line_track.matches & ((1U << TRACK_LEFT_CORNER) | (1U << TRACK_RIGHT_CORNER)))) return false;
    /* 循迹从当前朝向起步，避免上次手动转弯遗留的目标与找线纠偏争用。 */
    if (!Chassis_Control_Set_Target(chassis_control.yaw_deg)) return false;
    if (!Chassis_Control_Start()) return false;
    line_track.active = line_track.armed = true;
    line_track.error = TRACK_ERROR_NONE;
    line_track.corner_count = 0;
    line_track.replan_deferred_count = 0;
    Track_Clear_Correction();
    line_track.heading_deg = chassis_control.settings.target_yaw_deg;
    last_frame = grayscale.frame_count;
    Track_Enter(TRACK_STRAIGHT);
    return Track_Set_Motion(line_track.settings.cruise_speed, line_track.heading_deg);
}

void Line_Track_Task(void) {
    uint32_t now = HAL_GetTick();
    Track_Read_Gray(now); /* 采集仍由Module_Test_Task完成；这里持续更新灰度解释与诊断。 */
    if (!line_track.active) return;
    if (!chassis_control.running) {
        line_track.active = line_track.armed = false;
        line_track.error = TRACK_ERROR_CHASSIS;
        Track_Enter(TRACK_FAULT);
        return;
    }
    if (!line_track.gray_valid) { Track_Fail(TRACK_ERROR_GRAY); return; }
    if (line_track.state >= TRACK_APPROACH && now - maneuver_since > line_track.settings.timeout_ms) {
        Track_Fail(TRACK_ERROR_TIMEOUT); return;
    }

    Wheel_Feedback_t wheels;
    BSP_Wheel_Get_Feedback(&wheels);
    line_track.travel_counts = (float)((wheels.total_count[0] - start_count[0]) * CHASSIS_RIGHT_ENCODER_SIGN +
        (wheels.total_count[1] - start_count[1]) * CHASSIS_LEFT_ENCODER_SIGN) * 0.5f;

    bool aligned = fabsf(Track_Wrap(line_track.heading_deg - chassis_control.yaw_deg)) <= line_track.settings.tolerance_deg;
    /* 航向到位计时独立于灰度帧，但必须收到新的IMU帧才能宣布稳定。
     * 转弯期间仅保留灰度采集健康检查，不执行黑白规则、丢线或纠偏决策。 */
    if (line_track.state == TRACK_TURN) {
        if (!aligned || chassis_control.heading_trajectory_active ||
            fabsf(chassis_control.yaw_rate_deg_s) > CHASSIS_TURN_SETTLED_RATE) {
            turn_aligned = false;
            line_track.turn_aligned_ms = 0;
        } else if (jy61p_feedback.angle_frame_count != aligned_yaw_frame) {
            aligned_yaw_frame = jy61p_feedback.angle_frame_count;
            if (!turn_aligned) { turn_aligned = true; turn_aligned_since = now; }
            line_track.turn_aligned_ms = now - turn_aligned_since;
            if (line_track.turn_aligned_ms >= line_track.settings.turn_stable_ms) {
                Track_Enter(TRACK_RECOVER);
                /* 不复用转弯完成前已缓存的灰度帧做第一次找线决策。 */
                last_frame = grayscale.frame_count;
                return;
            }
        }
        last_frame = grayscale.frame_count;
        return;
    }

    if (grayscale.frame_count == last_frame) {
        if (recover_wait_frame) return;
        if (line_track.state == TRACK_STRAIGHT || line_track.state == TRACK_RECOVER || line_track.state == TRACK_REARM) {
            float correction = Track_Update_Correction(now);
            if (line_track.active)
                Track_Set_Motion(line_track.state == TRACK_STRAIGHT ? line_track.settings.cruise_speed :
                                 line_track.settings.turn_speed, line_track.heading_deg + correction);
        }
        return;
    }
    last_frame = grayscale.frame_count;
    recover_wait_frame = false;
    bool left = (line_track.matches & (1U << TRACK_LEFT_CORNER)) != 0;
    bool right = (line_track.matches & (1U << TRACK_RIGHT_CORNER)) != 0;
    bool centered = line_track.line_position_valid &&
        fabsf(line_track.line_position) <= line_track.settings.line_center_deadband && !left && !right;
    if (left && right) { Track_Fail(TRACK_ERROR_CONFLICT); return; }
    if (line_track.state != TRACK_TURN && line_track.state != TRACK_APPROACH) {
        if ((!line_track.mask || !line_track.line_position_valid) && !left && !right) {
            if (!lost) { lost = true; lost_since = now; }
            if (now - lost_since >= line_track.settings.lost_ms) { Track_Fail(TRACK_ERROR_LOST); return; }
        } else lost = false;
    }
    switch (line_track.state) {
    case TRACK_STRAIGHT:
        if (!Track_Set_Motion(line_track.settings.cruise_speed,
                              line_track.heading_deg + Track_Update_Correction(now))) return;
        if (line_track.armed && (left || right)) {
            line_track.turn_direction = left ? 1 : -1;
            Track_Enter(left ? TRACK_CONFIRM_LEFT : TRACK_CONFIRM_RIGHT);
            Track_Held(true, line_track.settings.confirm_ms, now);
        }
        break;
    case TRACK_CONFIRM_LEFT:
    case TRACK_CONFIRM_RIGHT: {
        bool candidate = line_track.turn_direction > 0 ? left : right;
        if (!candidate) { Track_Enter(TRACK_STRAIGHT); break; }
        if (Track_Held(true, line_track.settings.confirm_ms, now)) {
            line_track.armed = false;
            ++line_track.corner_count;
            maneuver_since = now;
            Track_Enter(TRACK_APPROACH);
            if (!Track_Set_Motion(line_track.settings.turn_speed, line_track.heading_deg)) return;
        }
        break;
    }
    case TRACK_APPROACH:
        if (line_track.travel_counts >= line_track.settings.approach_counts &&
            chassis_control.ramp_speed <= line_track.settings.turn_speed + 0.1f) {
            line_track.heading_deg = chassis_control.yaw_deg + line_track.turn_direction * line_track.settings.turn_deg;
            if (!Chassis_Control_Set_Target(line_track.heading_deg)) { Track_Fail(TRACK_ERROR_CHASSIS); return; }
            Track_Enter(TRACK_TURN);
        }
        break;
    case TRACK_TURN:
        /* 灰度帧继续采集、显示，但不参与该次转弯的运动决策。 */
        break;
    case TRACK_RECOVER: {
        float correction = Track_Update_Correction(now);
        if (!line_track.active) return;
        if (!Track_Set_Motion(line_track.settings.turn_speed, line_track.heading_deg + correction)) return;
        if (Track_Held(centered && aligned && fabsf(line_track.correction_deg) < 0.2f &&
                       fabsf(line_track.correction_rate_deg_s) < 0.5f, line_track.settings.settle_ms, now)) Track_Enter(TRACK_REARM);
        break;
    }
    case TRACK_REARM:
        if (!Track_Set_Motion(line_track.settings.turn_speed,
                              line_track.heading_deg + Track_Update_Correction(now))) return;
        if (!centered && !left && !right) { Track_Enter(TRACK_RECOVER); break; }
        if (Track_Held(centered && aligned && fabsf(line_track.correction_deg) < 0.2f &&
                       fabsf(line_track.correction_rate_deg_s) < 0.5f, line_track.settings.rearm_ms, now) &&
            line_track.travel_counts >= line_track.settings.rearm_counts) {
            line_track.armed = true;
            Track_Enter(TRACK_STRAIGHT);
            if (!Track_Set_Motion(line_track.settings.cruise_speed, line_track.heading_deg)) return;
        }
        break;
    default: break;
    }
}
