#include "remote_control.h"
#include "remote_protocol.h"
#include "bsp_bluetooth_uart.h"
#include "module_test.h"
#include "chassis_control.h"
#include "line_track.h"
#include "gimbal_control.h"
#include "bsp_motor_uart.h"
#include <stdio.h>
#include <string.h>
#include <math.h>

Remote_Control_t remote_control;
_Static_assert(TRACK_VALUE_COUNT == REMOTE_TRACK_VALUE_COUNT, "Track protocol size mismatch");
static Remote_Parser_t parser;
static uint32_t telemetry_ms, gray_ms, settings_ms, track_ms, previous_faults;
static uint32_t gimbal_ms, reset_ms, reset_sequence;
static uint8_t gimbal_axis, reset_stage; // 1等待停止确认，2等待复位ACK发送完成
static char replies[8][128];
static uint8_t reply_read, reply_write, reply_count;

static void Remote_Stop(Chassis_Fault_e fault) {
    Line_Track_Stop();
    Chassis_Control_Stop(fault);
    /* 遥控器停止或链路异常时，云台两轴也发送停止报文。 */
    if (fault == CHASSIS_FAULT_LINK) Gimbal_Link_Lost();
    else Gimbal_Stop_All();
    module_test.wheel_start_pending = false;
    remote_control.running = false;
}

static void Remote_Execute(const Remote_Request_t *request) {
    if (reply_count == 8) {
        ++remote_control.rejected_count;
        if (request->command == REMOTE_STOP) Remote_Stop(CHASSIS_FAULT_NONE);
        return;
    }
    bool ok = true;
    const char *message = "OK";
    bool stopped = !chassis_control.running && !wheel_feedback.running && !Gimbal_Any_Active();
    if (reset_stage && request->command != REMOTE_PING && request->command != REMOTE_STATUS &&
        request->command != REMOTE_STOP) { ok = false; message = "RESET_IN_PROGRESS"; goto reply; }
    if ((module_test.gray_capture_state == 1 || module_test.gray_capture_state == 2) &&
        request->command != REMOTE_PING && request->command != REMOTE_STATUS &&
        request->command != REMOTE_STOP) {
        ok=false; message="GRAY_CAPTURING_KEEP_STILL"; goto reply;
    }
    switch (request->command) {
    case REMOTE_RESET:
        Remote_Stop(CHASSIS_FAULT_NONE);
        reset_sequence = request->sequence;
        reset_ms = HAL_GetTick();
        reset_stage = 1;
        return; // 最终ACK在两轴停止确认后发送，超时则拒绝复位
    case REMOTE_GIMBAL_STOP:
        Gimbal_Stop((uint8_t)request->values[0]);
        message = "STOP_REQUESTED";
        break;
    case REMOTE_GIMBAL_CONFIG:
    case REMOTE_GIMBAL_TARGET:
    case REMOTE_GIMBAL_RELATIVE:
    case REMOTE_GIMBAL_JOG:
    case REMOTE_GIMBAL_ZERO:
    case REMOTE_GIMBAL_HOME_SET: {
        uint8_t axis = (uint8_t)request->values[0];
        const int32_t *v = request->values;
        if (remote_control.operating_mode != REMOTE_OPERATING_DEBUG) {
            ok = false; message = "APP_MODE_LOCKED"; break;
        }
        if (chassis_control.running || wheel_feedback.running) {
            ok = false; message = "STOP_CHASSIS_FIRST"; break;
        }
        if (request->command == REMOTE_GIMBAL_CONFIG) {
            Gimbal_Settings_t settings = {v[1]/1000.0f, v[2]/1000.0f, v[3]/1000.0f,
                v[4]/1000.0f, v[5]/1000.0f, v[6]/1000.0f, v[7]/1000.0f};
            ok = Gimbal_Configure(axis, &settings);
            message = ok ? "GIMBAL_CONFIGURED_RAM" : "STOP_AXIS_OR_CHECK_PARAMETERS";
        } else if (request->command == REMOTE_GIMBAL_ZERO) {
            ok = Gimbal_Zero_Current(axis);
            message = ok ? "GIMBAL_ZEROED" : "NEED_CONFIRMED_STOP_AND_FRESH_POSITION";
        } else if (request->command == REMOTE_GIMBAL_HOME_SET) {
            ok = Gimbal_Set_Mechanical_Home(axis);
            message = ok ? "GIMBAL_HOME_SETTING" : "STOP_AXIS_AND_CHECK_FRESH_FEEDBACK";
        } else {
            if (request->command == REMOTE_GIMBAL_TARGET) ok = Gimbal_Set_Target_Angle(axis, v[1]/1000.0f);
            else if (request->command == REMOTE_GIMBAL_RELATIVE) ok = Gimbal_Move_Relative(axis, v[1]/1000.0f);
            else ok = v[2] > 0 && Gimbal_Jog(axis, v[1]/1000.0f, (uint32_t)v[2]);
            message = ok ? "GIMBAL_ACCEPTED" : "CHECK_FEEDBACK_STATE_AND_ANGLE_LIMIT";
            if (ok) { remote_control.last_ping_ms = HAL_GetTick(); remote_control.link_timeout = false; }
        }
        gimbal_axis = axis;
        gimbal_ms = HAL_GetTick() - 500U;
        break;
    }
    case REMOTE_PING:
        remote_control.last_ping_ms = HAL_GetTick();
        remote_control.link_timeout = false;
        break;
    case REMOTE_STATUS:
        telemetry_ms = HAL_GetTick() - REMOTE_TELEMETRY_PERIOD_MS;
        settings_ms = HAL_GetTick() - 1000U;
        gray_ms = HAL_GetTick() - 500U;
        track_ms = HAL_GetTick() - 250U;
        break;
    case REMOTE_STOP: Remote_Stop(CHASSIS_FAULT_NONE); break;
    case REMOTE_SET_OPERATING_MODE:
        if (!stopped) { ok = false; message = "STOP_FIRST"; break; }
        remote_control.operating_mode = request->values[0] ? REMOTE_OPERATING_APPLICATION : REMOTE_OPERATING_DEBUG;
        message = remote_control.operating_mode == REMOTE_OPERATING_APPLICATION ? "MODE_APP" : "MODE_DEBUG";
        break;
    case REMOTE_TURN_TIME:
        if (!stopped) { ok = false; message = "STOP_FIRST"; break; }
        chassis_control.turn_90_duration_s = request->values[0] / 1000.0f;
        message = "TURN_TIME_APPLIED_RAM";
        settings_ms = HAL_GetTick() - 1000U;
        break;
    case REMOTE_SET_BASE_SPEED: {
        if (!stopped) { ok = false; message = "STOP_FIRST"; break; }
        if (request->values[0] > 500 || request->values[0] < line_track.settings.turn_speed) {
            ok = false; message = "BASE_MUST_BE_TURN_SPEED_TO_500"; break;
        }
        Chassis_Settings_t settings = chassis_control.settings;
        settings.base_speed = (float)request->values[0];
        ok = Chassis_Control_Configure(&settings);
        if (ok) line_track.settings.cruise_speed = (uint16_t)request->values[0];
        message = ok ? "BASE_APPLIED" : "INVALID_BASE_SPEED";
        settings_ms = HAL_GetTick() - 1000U;
        track_ms = HAL_GetTick() - 250U;
        break;
    }
    case REMOTE_CONFIG: {
        if (remote_control.operating_mode == REMOTE_OPERATING_APPLICATION) {
            ok = false; message = "APP_MODE_LOCKED"; break;
        }
        if (!stopped) { ok = false; message = "STOP_FIRST"; break; }
        const int32_t *v = request->values;
        Chassis_Settings_t settings = {(float)v[0], v[1] / 1000.0f,
            v[2] / 1000.0f, v[3] / 1000.0f, v[4] / 1000.0f,
            v[5] / 1000.0f, v[6] / 1000.0f, v[7] / 1000.0f, v[8] / 1000.0f, v[9] / 1000.0f, v[10] / 1000.0f};
        ok = Chassis_Control_Configure(&settings);
        message = ok ? "APPLIED" : "INVALID_SETTINGS";
        settings_ms = HAL_GetTick() - 1000U;
        break;
    }
    case REMOTE_TRACK_CONFIG:
        if (remote_control.operating_mode == REMOTE_OPERATING_APPLICATION) {
            ok = false; message = "APP_MODE_LOCKED"; break;
        }
        ok = stopped && Line_Track_Configure(request->values);
        message = !stopped ? "STOP_FIRST" : (ok ? "TRACK_APPLIED" : "INVALID_TRACK_SETTINGS");
        track_ms = HAL_GetTick() - 250U;
        break;
    case REMOTE_RUN_TRACK:
    case REMOTE_RUN_HOLD:
        if (Gimbal_Any_Active()) { ok = false; message = "STOP_GIMBAL_FIRST"; break; }
        ok = request->command == REMOTE_RUN_TRACK ? Line_Track_Start() : Chassis_Control_Start();
        message = ok ? "RUNNING" : "NOT_READY_OR_ALREADY_RUNNING";
        if (ok) {
            module_test.wheel_start_pending = false;
            remote_control.last_ping_ms = HAL_GetTick();
            remote_control.link_timeout = false;
        }
        break;
    case REMOTE_ZERO_CURRENT:
        ok = stopped && Chassis_Control_Zero_Current();
        message = !stopped ? "STOP_FIRST" : (ok ? "CURRENT_YAW_ZEROED" : "YAW_NOT_READY");
        settings_ms = HAL_GetTick() - 1000U;
        telemetry_ms = HAL_GetTick() - REMOTE_TELEMETRY_PERIOD_MS;
        break;
    case REMOTE_ZERO:
        ok = stopped && Chassis_Control_Zero();
        message = ok ? "WAIT_STABLE_YAW" : "STOP_FIRST";
        break;
    case REMOTE_TARGET:
    case REMOTE_TURN:
        if (remote_control.operating_mode == REMOTE_OPERATING_APPLICATION) {
            ok = false; message = "APP_MODE_LOCKED"; break;
        }
        if (line_track.active) { ok = false; message = "STOP_TRACK_FIRST"; break; }
        ok = request->command == REMOTE_TURN ? Chassis_Control_Turn(request->values[0] / 1000.0f) :
                                             Chassis_Control_Set_Target(request->values[0] / 1000.0f);
        message = ok ? "TARGET_APPLIED" : "YAW_NOT_READY_OR_TARGET_RANGE";
        settings_ms = HAL_GetTick() - 1000U;
        break;
    case REMOTE_BLACK:
    case REMOTE_WHITE:
        if (remote_control.operating_mode == REMOTE_OPERATING_APPLICATION) {
            ok = false; message = "APP_MODE_LOCKED"; break;
        }
        if (!stopped) { ok = false; message = "STOP_FIRST"; break; }
        ok = Module_Test_Grayscale_Capture(request->command == REMOTE_WHITE);
        message = ok ? "CAPTURE_STARTED_KEEP_STILL" : "GRAY_BUSY_OR_INVALID";
        gray_ms = HAL_GetTick() - 500U;
        break;
    default: ok = false; message = "INVALID_COMMAND"; break;
    }
reply:
    remote_control.running = chassis_control.running || Gimbal_Any_Active();
    remote_control.last_sequence = request->sequence;
    if (!ok) ++remote_control.rejected_count;
    snprintf(replies[reply_write], sizeof replies[0],
             "{\"type\":\"ack\",\"seq\":%lu,\"ok\":%s,\"message\":\"%s\"}\r\n",
             (unsigned long)request->sequence, ok ? "true" : "false", message);
    reply_write = (uint8_t)((reply_write + 1U) % 8U);
    ++reply_count;
}

static long Remote_Milli(float value) { return (long)lroundf(value * 1000.0f); }

/* 分包发送控制、灰度、已应用参数。115200下保留心跳/ACK带宽，不在主循环阻塞打印。 */
static bool Remote_Telemetry(uint8_t kind) {
    char text[1024];
    int length;
    uint32_t now = HAL_GetTick();
    Chassis_Control_t *c = &chassis_control;
    if (kind == 4) {
        uint8_t axis = gimbal_axis;
        Gimbal_Control_t *g = &gimbal_control[axis];
        const EMM_Motor_Feedback_t *f = axis ? &emm_pitch_feedback : &emm_motor_feedback;
        volatile Motor_UART_Debug_t *uart = axis ? &pitch_uart_debug : &motor_uart_debug;
        length = snprintf(text, sizeof text,
            "{\"type\":\"telemetry\",\"protocol\":2,\"kind\":\"gimbal\",\"axis\":%u,\"ms\":%lu,"
            "\"state\":%u,\"fault\":%u,\"zero\":%u,\"home\":%u,\"home_status\":%u,\"valid\":%u,\"enabled\":%u,\"stopped\":%u,\"reached\":%u,"
            "\"position\":%ld,\"target\":%ld,\"error\":%ld,\"speed\":%ld,\"output\":%ld,\"command\":%d,"
            "\"age\":%lu,\"sample\":%lu,\"dt\":%lu,\"rx\":%lu,\"tx\":%lu,\"frames\":%lu,\"timeouts\":%lu,"
            "\"failed_function\":%u,\"failed_reply\":%u,\"failed_status\":%u,\"failed_ms\":%lu,\"invalid_frames\":%lu,\"uart_error\":%lu,"
            "\"uart_errors\":%lu,\"uart_error_ms\":%lu,\"uart_restarts\":%lu,\"uart_restart_result\":%u,"
            "\"uart_fe\":%lu,\"uart_ne\":%lu,\"uart_ore\":%lu,\"uart_overflow\":%lu,\"stream_resets\":%lu,\"ambiguous_replies\":%lu,"
            "\"values\":[%ld,%ld,%ld,%ld,%ld,%ld,%ld]}\r\n",
            axis, (unsigned long)now, g->state, g->fault, g->zero_ready, g->mechanical_home_saved,
            f->homing_status_valid ? f->homing_status : 0U, g->position_fresh,
            f->enabled, g->stop_confirmed, g->reached, Remote_Milli(g->actual_angle_deg),
            Remote_Milli(g->target_angle_deg), Remote_Milli(g->angle_error_deg), Remote_Milli(g->actual_speed_rpm),
            Remote_Milli(g->output_speed_rpm), g->command_speed_rpm, (unsigned long)g->position_age_ms,
            (unsigned long)g->sample_count, (unsigned long)g->sample_interval_ms,
            (unsigned long)uart->rx_bytes, (unsigned long)uart->tx_frames,
            (unsigned long)f->feedback_frame_count, (unsigned long)f->command_timeout_count,
            f->failed_function, f->failed_reply, f->failed_status, (unsigned long)f->failed_time_ms,
            (unsigned long)f->invalid_frame_count, (unsigned long)uart->last_uart_error,
            (unsigned long)uart->error_count, (unsigned long)uart->error_time_ms,
            (unsigned long)uart->restart_count, (unsigned)uart->last_restart_result,
            (unsigned long)uart->framing_errors, (unsigned long)uart->noise_errors,
            (unsigned long)uart->overrun_errors, (unsigned long)uart->overflow_count,
            (unsigned long)f->stream_reset_count, (unsigned long)f->ambiguous_reply_count,
            Remote_Milli(g->settings.kp), Remote_Milli(g->settings.ki), Remote_Milli(g->settings.kd),
            Remote_Milli(g->settings.max_speed_rpm), Remote_Milli(g->settings.deadband_deg),
            Remote_Milli(g->settings.minimum_angle_deg), Remote_Milli(g->settings.maximum_angle_deg));
    } else if (kind == 0) {
        Wheel_Feedback_t wheels;
        BSP_Wheel_Get_Feedback(&wheels);
        length = snprintf(text, sizeof text,
            "{\"type\":\"telemetry\",\"protocol\":2,\"kind\":\"control\",\"ms\":%lu,\"sample\":%lu,"
            "\"running\":%u,\"gimbal_active\":%u,\"gimbal_stopped\":%u,\"mode\":%u,\"remote_mode\":%u,\"fault\":%u,\"timeout\":%u,\"zero\":%u,\"imu_valid\":%u,\"imu_age\":%lu,"
            "\"yaw\":%ld,\"target_yaw\":%ld,\"error\":%ld,\"delta\":%ld,\"base\":%ld,\"ramp\":%ld,"
            "\"encoder\":[%ld,%ld],\"speed\":[%ld,%ld],\"target\":[%ld,%ld],\"pwm\":[%d,%d],"
            "\"sat\":[%u,%u,%u],\"integral\":[%ld,%ld,%ld],\"dt\":%lu}\r\n",
            (unsigned long)now, (unsigned long)c->sample_count, c->running, Gimbal_Any_Active(), Gimbal_All_Stopped_Confirmed(), c->mode, remote_control.operating_mode, c->fault,
            remote_control.link_timeout, c->yaw_zero_ready,
            jy61p_feedback.angle_valid && c->imu_age_ms <= CHASSIS_IMU_MAX_AGE_MS, (unsigned long)c->imu_age_ms,
            Remote_Milli(c->yaw_deg), Remote_Milli(c->reference_yaw_deg), Remote_Milli(c->yaw_error_deg),
            Remote_Milli(c->delta_speed), Remote_Milli(c->settings.base_speed), Remote_Milli(c->ramp_speed),
            (long)wheels.count_per_10ms[0], (long)wheels.count_per_10ms[1],
            Remote_Milli(c->speed_feedback[0]), Remote_Milli(c->speed_feedback[1]),
            Remote_Milli(c->speed_target[0]), Remote_Milli(c->speed_target[1]), wheels.pwm_permille[0], wheels.pwm_permille[1],
            c->angle_saturated, c->speed_saturated[0], c->speed_saturated[1],
            Remote_Milli(c->angle_pid.integral_output), Remote_Milli(c->speed_pid[0].integral_output),
            Remote_Milli(c->speed_pid[1].integral_output), (unsigned long)c->sample_interval_ms);
    } else if (kind == 1) {
        length = snprintf(text, sizeof text,
            "{\"type\":\"telemetry\",\"protocol\":2,\"kind\":\"settings\",\"ms\":%lu,"
            "\"values\":[%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld],\"pwm_limit\":%ld,\"delta_limit\":%ld,\"turn_time_ms\":%ld}\r\n",
            (unsigned long)now, (long)c->settings.base_speed, Remote_Milli(c->settings.target_yaw_deg),
            Remote_Milli(c->settings.angle_kp), Remote_Milli(c->settings.angle_ki), Remote_Milli(c->settings.angle_kd),
            Remote_Milli(c->settings.speed_kp), Remote_Milli(c->settings.speed_ki), Remote_Milli(c->settings.speed_kd),
            Remote_Milli(c->settings.left_speed_kp), Remote_Milli(c->settings.left_speed_ki), Remote_Milli(c->settings.left_speed_kd),
            (long)CHASSIS_PWM_LIMIT, (long)CHASSIS_DELTA_SPEED_LIMIT, Remote_Milli(c->turn_90_duration_s));
    } else if (kind == 3) {
        int32_t values[TRACK_VALUE_COUNT];
        Line_Track_Get_Values(values);
        length = snprintf(text, sizeof text,
            "{\"type\":\"telemetry\",\"protocol\":2,\"kind\":\"track\",\"version\":3,\"ms\":%lu,"
            "\"active\":%u,\"state\":%u,\"error\":%u,\"valid\":%u,\"mask\":%u,\"matches\":%u,"
            "\"armed\":%u,\"held_ms\":%lu,\"corners\":%lu,\"heading\":%ld,\"travel\":%ld,"
            "\"line_position\":%ld,\"line_position_valid\":%u,\"correction_target\":%ld,"
            "\"correction\":%ld,\"correction_rate\":%ld,\"correction_accel\":%ld,\"turn_aligned_ms\":%lu,\"replan_deferred\":%lu,\"values\":[",
            (unsigned long)now, line_track.active, line_track.state, line_track.error, line_track.gray_valid,
            line_track.mask, line_track.matches, line_track.armed, (unsigned long)line_track.held_ms,
            (unsigned long)line_track.corner_count, Remote_Milli(line_track.heading_deg),
            (long)lroundf(line_track.travel_counts), (long)lroundf(line_track.line_position),
            line_track.line_position_valid, Remote_Milli(line_track.correction_target_deg),
            Remote_Milli(line_track.correction_deg), Remote_Milli(line_track.correction_rate_deg_s),
            Remote_Milli(line_track.correction_accel_deg_s2), (unsigned long)line_track.turn_aligned_ms,
            (unsigned long)line_track.replan_deferred_count);
        for (uint8_t i = 0; i < TRACK_VALUE_COUNT && length > 0 && length < (int)sizeof text; ++i)
            length += snprintf(text + length, sizeof text - (size_t)length, "%s%ld", i ? "," : "", (long)values[i]);
        if (length > 0 && length < (int)sizeof text)
            length += snprintf(text + length, sizeof text - (size_t)length, "]}\r\n");
    } else {
        length = snprintf(text, sizeof text,
            "{\"type\":\"telemetry\",\"protocol\":2,\"kind\":\"gray\",\"ms\":%lu,"
            "\"valid\":%u,\"calibrated\":%u,\"black_captured\":%u,\"white_captured\":%u,"
            "\"capture_state\":%u,\"capture_progress\":%u,\"capture_bad_mask\":%u,"
            "\"raw\":[%u,%u,%u,%u,%u,%u,%u,%u],\"norm\":[%u,%u,%u,%u,%u,%u,%u,%u],"
            "\"black\":[%u,%u,%u,%u,%u,%u,%u,%u],\"white\":[%u,%u,%u,%u,%u,%u,%u,%u],\"mask\":%u}\r\n",
            (unsigned long)now, grayscale.valid && grayscale_raw.valid && now - grayscale_raw.update_time_ms <= 100U,
            grayscale.calibrated, module_test.black_captured, module_test.white_captured,
            module_test.gray_capture_state, module_test.gray_capture_progress,
            module_test.gray_capture_bad_mask,
            grayscale_raw.raw[0], grayscale_raw.raw[1], grayscale_raw.raw[2], grayscale_raw.raw[3],
            grayscale_raw.raw[4], grayscale_raw.raw[5], grayscale_raw.raw[6], grayscale_raw.raw[7],
            grayscale.normalized[0], grayscale.normalized[1], grayscale.normalized[2], grayscale.normalized[3],
            grayscale.normalized[4], grayscale.normalized[5], grayscale.normalized[6], grayscale.normalized[7],
            module_test.black[0], module_test.black[1], module_test.black[2], module_test.black[3],
            module_test.black[4], module_test.black[5], module_test.black[6], module_test.black[7],
            module_test.white[0], module_test.white[1], module_test.white[2], module_test.white[3],
            module_test.white[4], module_test.white[5], module_test.white[6], module_test.white[7], grayscale.black_mask);
    }
    if (length <= 0 || length >= (int)sizeof text) { ++remote_control.tx_errors; return false; }
    HAL_StatusTypeDef result = BSP_BluetoothUART_Send((uint8_t *)text, (uint16_t)length);
    if (result != HAL_OK && result != HAL_BUSY) ++remote_control.tx_errors;
    return result == HAL_OK;
}

void Remote_Control_Init(void) {
    memset(&remote_control, 0, sizeof remote_control);
    remote_control.operating_mode = REMOTE_OPERATING_DEBUG;
    module_test.wheel_start_pending = false;
    Chassis_Control_Init();
    Line_Track_Init();
    remote_control.ready = BSP_BluetoothUART_Init() == HAL_OK;
    Remote_Parser_Reset(&parser);
    reply_read = reply_write = reply_count = 0;
    previous_faults = 0;
    telemetry_ms = gray_ms = settings_ms = track_ms = gimbal_ms = HAL_GetTick();
    reset_stage = gimbal_axis = 0;
}

void Remote_Control_Task(void) {
    if (!remote_control.link_timeout && (chassis_control.running || Gimbal_Requires_Link()) &&
        HAL_GetTick() - remote_control.last_ping_ms > REMOTE_HEARTBEAT_TIMEOUT_MS) {
        Remote_Stop(CHASSIS_FAULT_LINK);
        remote_control.link_timeout = true;
    }
    Chassis_Control_Task();
    Line_Track_Task();
    remote_control.running = chassis_control.running || Gimbal_Any_Active();
    if (!remote_control.ready) return;
    BSP_BluetoothUART_Task();
    uint32_t faults = bluetooth_uart_debug.error_count + bluetooth_uart_debug.overflow_count + bluetooth_uart_debug.restart_count;
    if (faults != previous_faults) {
        previous_faults = faults;
        Remote_Parser_Reset(&parser);
        parser.discard = true;
        Remote_Stop(CHASSIS_FAULT_LINK);
    }
    uint8_t bytes[128];
    size_t size = BSP_BluetoothUART_Read(bytes, sizeof bytes);
    Remote_Parser_Input(&parser, bytes, size, Remote_Execute);
    if (reset_stage == 1 && reply_count < 8 &&
        (Gimbal_All_Stopped_Confirmed() || HAL_GetTick() - reset_ms >= 700U)) {
        bool ready = Gimbal_All_Stopped_Confirmed();
        snprintf(replies[reply_write], sizeof replies[0],
            "{\"type\":\"ack\",\"seq\":%lu,\"ok\":%s,\"message\":\"%s\"}\r\n",
            (unsigned long)reset_sequence, ready ? "true" : "false",
            ready ? "RESETTING" : "RESET_DENIED_MOTOR_STOP_UNCONFIRMED");
        reply_write = (uint8_t)((reply_write + 1U) % 8U); ++reply_count;
        reset_stage = ready ? 2 : 0;
        reset_ms = HAL_GetTick();
    }
    if (reset_stage == 2 && !reply_count && BSP_BluetoothUART_TxIdle() && HAL_GetTick() - reset_ms >= 100U) {
        NVIC_SystemReset();
        return;
    }
    if (reply_count) {
        HAL_StatusTypeDef result = BSP_BluetoothUART_Send((uint8_t *)replies[reply_read], (uint16_t)strlen(replies[reply_read]));
        if (result == HAL_OK) { reply_read = (uint8_t)((reply_read + 1U) % 8U); --reply_count; }
        else if (result != HAL_BUSY) ++remote_control.tx_errors;
    } else if (reset_stage == 2) {
        return; // 让复位ACK发送完成，不再追加遥测
    } else if (HAL_GetTick() - telemetry_ms >= (Gimbal_Any_Active() ? 200U : REMOTE_TELEMETRY_PERIOD_MS)) {
        if (Remote_Telemetry(0)) telemetry_ms = HAL_GetTick();
    } else if (HAL_GetTick() - gimbal_ms >= (Gimbal_Any_Active() ? 100U : 500U)) {
        if (Remote_Telemetry(4)) { gimbal_ms = HAL_GetTick(); gimbal_axis ^= 1U; }
    } else if (HAL_GetTick() - settings_ms >= 3000U) {
        if (Remote_Telemetry(1)) settings_ms = HAL_GetTick();
    } else if (HAL_GetTick() - gray_ms >= 1000U) {
        if (Remote_Telemetry(2)) gray_ms = HAL_GetTick();
    } else if (HAL_GetTick() - track_ms >= (Gimbal_Any_Active() ? 2000U : 500U)) {
        if (Remote_Telemetry(3)) track_ms = HAL_GetTick();
    }
}
