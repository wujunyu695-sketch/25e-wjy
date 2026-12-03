#ifndef LINE_TRACK_H
#define LINE_TRACK_H
#include <stdbool.h>
#include <stdint.h>

/* 规则按物理位置L1~L8（沿前进方向看，从左到右）编码，bit0是L1。
 * care=1表示参与判断，black=1要求黑、0要求白；care=0即“不关心”。 */
#define TRACK_RULE_COUNT 5U
#define TRACK_VALUE_COUNT 31U
#define TRACK_GRAY_MAX_AGE_MS 100U
/* 试车起点，尚未实车整定；协议中的角度/角速度/角加速度采用千分数。 */
#define TRACK_DEFAULT_TOLERANCE_MDEG        1000
#define TRACK_DEFAULT_TURN_STABLE_MS         200
#define TRACK_DEFAULT_CORRECTION_MDEG       3000
#define TRACK_DEFAULT_LINE_SIGNAL_MIN        600
#define TRACK_DEFAULT_CENTER_DEADBAND        350
#define TRACK_DEFAULT_RATE_MDEG_S          30000
#define TRACK_DEFAULT_ACCEL_MDEG_S2       120000
#define TRACK_DEFAULT_PLAN_MS                350
typedef enum { TRACK_CENTER, TRACK_LEFT_CORNER, TRACK_RIGHT_CORNER,
               TRACK_BIAS_LEFT, TRACK_BIAS_RIGHT } Track_Rule_e;
typedef enum { TRACK_STOPPED, TRACK_STRAIGHT, TRACK_CONFIRM_LEFT, TRACK_CONFIRM_RIGHT,
               TRACK_APPROACH, TRACK_TURN, TRACK_RECOVER, TRACK_REARM, TRACK_FAULT } Track_State_e;
typedef enum { TRACK_ERROR_NONE, TRACK_ERROR_GRAY, TRACK_ERROR_LOST,
               TRACK_ERROR_CONFLICT, TRACK_ERROR_TIMEOUT, TRACK_ERROR_CHASSIS } Track_Error_e;
typedef struct { uint8_t care, black; } Track_Rule_t;
typedef struct {
    bool reverse, mapping_confirmed;
    uint16_t cruise_speed, turn_speed;
    uint32_t approach_counts, confirm_ms, settle_ms, rearm_ms, lost_ms, timeout_ms;
    float tolerance_deg, correction_deg, turn_deg;
    uint32_t turn_stable_ms;  // 航向误差连续满足容差的时间，ms
    uint16_t line_signal_min; // 八路黑度之和下限，每路黑度=1000-归一化值
    uint16_t line_center_deadband; // 加权位置死区，探头间隔1000，范围-3500~3500
    float correction_rate_limit_deg_s, correction_accel_limit_deg_s2; // °/s、°/s²
    uint16_t correction_plan_ms; // 五次曲线最短时长；必要时自动延长
    uint16_t correction_gain_mdeg_per_1000; // 每1000位置单位对应的纠偏角，毫度
    Track_Rule_t rules[TRACK_RULE_COUNT];
    uint32_t rearm_counts;
} Track_Settings_t;
typedef struct {
    Track_Settings_t settings;
    bool active, gray_valid, armed;
    Track_State_e state;
    Track_Error_e error;
    uint8_t mask, matches;
    int8_t turn_direction; // +1左转，-1右转
    uint32_t state_since_ms, held_ms, corner_count;
    float heading_deg, travel_counts;
    float line_position, correction_target_deg, correction_deg; // 位置左负右正；纠偏角左正右负
    float correction_rate_deg_s, correction_accel_deg_s2;
    bool line_position_valid;
    uint32_t turn_aligned_ms, replan_deferred_count;
} Line_Track_t;
extern Line_Track_t line_track;
void Line_Track_Init(void);
bool Line_Track_Configure(const int32_t values[TRACK_VALUE_COUNT]);
void Line_Track_Get_Values(int32_t values[TRACK_VALUE_COUNT]);
bool Line_Track_Start(void);
void Line_Track_Stop(void);
void Line_Track_Task(void);
#endif
