#include "vision_control.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
UART_HandleTypeDef huart1, pitch_uart;
static uint32_t tick;
static uint8_t reply[2][8], reply_size[2];
static int16_t last_speed[2];
static unsigned speed_count[2], tx_count;
static uint8_t last_frame[2][16];
static bool drop_reply[2];
uint32_t HAL_GetTick(void) {return tick;}
HAL_StatusTypeDef BSP_MotorUART_Init(void) {return HAL_OK;}
HAL_StatusTypeDef BSP_MotorUART_Bind(uint8_t index, UART_HandleTypeDef *uart) {return index == 1 && uart ? HAL_OK : HAL_ERROR;}
HAL_StatusTypeDef BSP_MotorUART_Init_Channel(uint8_t index) {return index < 2 ? HAL_OK : HAL_ERROR;}
void BSP_MotorUART_Task(void) {}
uint32_t BSP_MotorUART_Stream_Epoch(uint8_t index) {(void)index;return 0;}
HAL_StatusTypeDef BSP_MotorUART_Send_Channel(uint8_t index, const uint8_t *data, uint16_t size) {
    assert(data[0] == (index ? VISION_PITCH_ADDRESS : VISION_YAW_ADDRESS));
    assert(data[size - 1] == 0x6B);
    memcpy(last_frame[index], data, size);
    ++tx_count;
    if (data[1] == 0xF6) {
        assert(size == 8);
        int speed = (data[3] << 8) | data[4];
        last_speed[index] = data[2] ? -speed : speed;
        ++speed_count[index];
    }
    if (!drop_reply[index]) {
        reply[index][0] = data[0]; reply[index][1] = data[1];
        reply[index][2] = data[1] == 0x3A ? 1 : 2;
        reply[index][3] = 0x6B;
        reply_size[index] = 4;
    }
    return HAL_OK;
}
size_t BSP_MotorUART_Read_Channel(uint8_t index, uint8_t *data, size_t capacity) {
    assert(capacity >= reply_size[index]);
    size_t size = reply_size[index];
    memcpy(data, reply[index], size);reply_size[index] = 0;return size;
}
static void run(unsigned duration) {
    for (unsigned i = 0; i < duration; ++i) {++tick; Vision_Task();}
}
int main(void) {
    PID_t pid;
    PID_Init(&pid, 1, 1, 1, 10, 3);
    assert(PID_Calculate(&pid, 0, 100, 0.02f) == 10);
    assert(pid.integral_output == 0); // 饱和不继续积分
    PID_Clear(&pid);
    assert(PID_Calculate(&pid, 0, 0, 0.02f) == 0); // 首帧无微分冲击
    Vision_Init(NULL);
    assert(!Vision_Set_Enabled(true));
    assert(Vision_Bind_Pitch_UART(&pitch_uart));
    run(30);assert(tx_count == 0); // 上电不自动转动
    assert(Vision_Set_Enabled(true));
    assert(Vision_Update_Pixel(420, 340, true)); // x=+100,y=-100（左上原点输入）
    assert(vision_control.yaw_target_rpm == 3 && vision_control.pitch_target_rpm == -3);
    assert(Vision_Update_Pixel(420, 140, true));
    assert(vision_control.pitch_target_rpm == 3); // 屏幕上方为正
    assert(Vision_Update_Error(100, -100, true)); // 中心坐标直接传入，不翻转
    run(70);
    assert(vision_control.axis_state[0] == 4 && vision_control.axis_state[1] == 4);
    assert(last_speed[0] == 3 && last_speed[1] == -3);
    assert(emm_motor_feedback.feedback_frame_count && emm_pitch_feedback.feedback_frame_count);
    assert(Vision_Update_Error(320, -240, true));
    assert(abs(vision_control.yaw_target_rpm) <= 10 && abs(vision_control.pitch_target_rpm) <= 10);
    assert(Vision_Update_Error(3, -4, true));run(30);
    assert(last_speed[0] == 0 && last_speed[1] == 0); // 中心死区
    assert(Vision_Update_Error(-100, 100, true));run(30);
    assert(last_speed[0] == -3 && last_speed[1] == 3);
    run(230);
    assert(!vision_control.target_valid && last_speed[0] == 0 && last_speed[1] == 0);
    assert(!Vision_Update_Error(NAN, 1, true));
    assert(!Vision_Update_Error(321, 0, true));
    assert(Vision_Update_Error(100, 100, true));run(30);
    Vision_Set_Enabled(false);run(30);
    assert(last_speed[0] == 0 && last_speed[1] == 0);
    Vision_Set_Enabled(true);
    assert(!vision_control.target_valid); // 重新启用不使用旧目标
    run(30);
    drop_reply[1] = true;
    Vision_Update_Error(100, 100, true);
    run(300);
    assert(vision_control.axis_state[1] == 5);
    run(30);assert(last_speed[0] == 0 && last_speed[1] == 0);
    assert(speed_count[0] && speed_count[1]);
    puts("PASS: PID saturation/reset; independent addresses and feedback; sign/deadband; timeout/disable/fault stop");
}
