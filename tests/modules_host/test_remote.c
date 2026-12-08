/* 复用原模块HAL仿真，验证真实RemoteControl与轮子/灰度模块的连接。 */
#define main original_module_test_main
#include "test_modules.c"
#undef main
#include "remote_control.h"
#include "chassis_control.h"
#include "remote_protocol.h"
#include "bsp_bluetooth_uart.h"
#include "gimbal_control.h"
static unsigned reset_count;
void NVIC_SystemReset(void) { ++reset_count; }
bool BSP_BluetoothUART_TxIdle(void) { return true; }

volatile Bluetooth_UART_Debug_t bluetooth_uart_debug;
static uint8_t ingress[4096];
static size_t ingress_size;
static char output[1024];
HAL_StatusTypeDef BSP_BluetoothUART_Init(void) { return HAL_OK; }
void BSP_BluetoothUART_Task(void) {}
size_t BSP_BluetoothUART_Read(uint8_t *data, size_t capacity) {
    size_t count = ingress_size < capacity ? ingress_size : capacity;
    memcpy(data, ingress, count);
    memmove(ingress, ingress + count, ingress_size - count);
    ingress_size -= count;
    return count;
}
HAL_StatusTypeDef BSP_BluetoothUART_Send(const uint8_t *data, uint16_t size) {
    assert(size < sizeof output);
    memcpy(output, data, size);
    output[size] = 0;
    return HAL_OK;
}
static void input(const char *text) {
    assert(strlen(text) + ingress_size <= sizeof ingress);
    memcpy(ingress + ingress_size, text, strlen(text));
    ingress_size += strlen(text);
    do { Remote_Control_Task(); } while (ingress_size);
}
/* 真实控制模块配合HAL模拟，验证方向、时间、限幅与串口闭环接入。 */
static void sample(float yaw, int right, int left, bool fresh_imu) {
    tick += 10;
    htim3.counter = (uint16_t)(htim3.counter + right);
    htim4.counter = (uint16_t)(htim4.counter + left);
    BSP_Wheel_Sample_IRQHandler();
    if (fresh_imu) {
        jy61p_feedback.angle_deg[2] = yaw;
        jy61p_feedback.angle_valid = true;
        jy61p_feedback.angle_update_ms = tick;
        ++jy61p_feedback.angle_frame_count;
    }
    if (tick - remote_control.last_ping_ms >= 200) input("@100 PING\n");
    Remote_Control_Task();
}

#include "line_track_tests.h"
#include "gimbal_tests.h"

int main(void) {
    Module_Test_Init();
    Remote_Control_Init();
    assert(!module_test.wheel_start_pending && !Gimbal_Any_Active() &&
           module_test.stepper_ready[0] && module_test.stepper_ready[1]);
    /* 停车时每轴刷新间隔必须小于上位机2秒门限。 */
    uint32_t last_axis_tick[2] = {0,0};
    unsigned axis_packets[2] = {0,0};
    for (int n=0;n<600;++n) {
        tick += 10; output[0]=0; Remote_Control_Task();
        if (strstr(output,"\"kind\":\"gimbal\"")) {
            unsigned axis = strstr(output,"\"axis\":1") ? 1U : 0U;
            if (axis_packets[axis]) assert(tick-last_axis_tick[axis]<2000U);
            last_axis_tick[axis]=tick; ++axis_packets[axis];
        }
    }
    assert(axis_packets[0]>=4 && axis_packets[1]>=4);
    tick=0; Module_Test_Init(); Remote_Control_Init();
    input("@1 RUN HOLD\n");
    assert(!chassis_control.running && strstr(output,"NOT_READY"));
    for (int i=0;i<150;++i) sample(i%2 ? 160 : 179,0,0,true);
    assert(!chassis_control.yaw_zero_ready); // 移动/抖动的角度不能作为零点
    for (int i=0;i<250;++i) sample(179,0,0,i%5==0);
    assert(chassis_control.yaw_zero_ready && fabsf(chassis_control.yaw_deg)<0.01f);
    sample(-179,0,0,true);
    assert(fabsf(chassis_control.yaw_deg-2)<0.01f); // 跨界只变化2度
    input("@23 CONFIG base=2000;yaw=36000000;akp=100000;aki=20000;akd=20000;skp=10000;ski=50000;skd=1000\n");
    assert(strstr(output,"APPLIED")); // 千分数上界应精确转换，不被浮点乘法误拒绝
    input("@2 CONFIG base=800;yaw=0;akp=2000;aki=0;akd=0;skp=200;ski=600;skd=0\n");
    assert(strstr(output,"APPLIED"));
    input("@230 CONFIG base=800;yaw=0;akp=2000;aki=0;akd=0;skp=200;ski=600;skd=0;lkp=350;lki=700;lkd=10\n");
    assert(fabsf(chassis_control.settings.speed_kp-0.2f)<0.0001f);
    assert(fabsf(chassis_control.settings.left_speed_kp-0.35f)<0.0001f);
    assert(fabsf(chassis_control.speed_pid[0].kp-0.2f)<0.0001f);
    assert(fabsf(chassis_control.speed_pid[1].kp-0.35f)<0.0001f);
    input("@231 CONFIG base=800;yaw=0;akp=2000;aki=0;akd=0;skp=900;ski=600;skd=0;lkp=350;lki=700;lkd=1001\n");
    assert(fabsf(chassis_control.settings.speed_kp-0.2f)<0.0001f);
    input("@3 CONFIG base=800;yaw=0;akp=2000;aki=0;akd=0;skp=200;ski=600;skd=1001\n");
    assert(strstr(output,"INVALID_COMMAND") && chassis_control.settings.speed_kd==0);
    input("@4 RUN HO");
    assert(!chassis_control.running);
    input("LD\n");
    assert(chassis_control.running);
    for(int i=0;i<200;++i) sample(179,0,0,i%5==0);
    assert(chassis_control.running && chassis_control.ramp_speed==800);
    sample(129,600,-570,true); // 相对yaw=-50，向左纠偏：右快、左慢
    assert(chassis_control.speed_feedback[0]==600 && chassis_control.speed_feedback[1]==570);
    assert(chassis_control.delta_speed<0);
    assert(chassis_control.speed_target[0]>800 && chassis_control.speed_target[1]<800);
    assert(wheel_feedback.pwm_permille[0]>=0 && wheel_feedback.pwm_permille[1]>=0);
    input("@5 TURN 90000\n");
    assert(fabsf(chassis_control.settings.target_yaw_deg-40)<0.01f);
    assert(chassis_control.angle_pid.integral_output==0);
    input("@6 CONFIG base=300;yaw=0;akp=2000;aki=0;akd=0;skp=200;ski=600;skd=0\n");
    assert(strstr(output,"STOP_FIRST") && chassis_control.settings.base_speed==800);
    input("@7 CAL BLACK\n");
    assert(strstr(output,"STOP_FIRST"));
    for(int i=0;i<30;++i) sample(129,500,-500,false);
    assert(!chassis_control.running && chassis_control.fault==CHASSIS_FAULT_IMU);
    assert(chassis_control.speed_pid[0].integral_output==0 && !wheel_feedback.running);
    input("@8 RUN SPEED\n");
    assert(!chassis_control.running && strstr(output,"INVALID_COMMAND")); // 禁止绕过角度环
    input("@24 RUN HOLD\n");
    assert(!chassis_control.running); // 过期IMU不能启动
    sample(179,0,0,true);
    input("@25 RUN HOLD\n");
    assert(chassis_control.running);
    input("@26 ZERO CURRENT\n");
    assert(strstr(output,"STOP_FIRST"));
    for(int i=0;i<5;++i) sample(179,0,0,true);
    tick += 1501;
    Remote_Control_Task();
    assert(!chassis_control.running && remote_control.link_timeout);
    input("@9 PING\n");
    assert(!chassis_control.running);
    sample(179,0,0,true);
    input("@10 RUN HOLD\n");
    tick+=10; BSP_Wheel_Sample_IRQHandler();
    tick+=10; BSP_Wheel_Sample_IRQHandler();
    Remote_Control_Task(); // 控制拍丢失禁止恢复旧积分继续输出
    assert(chassis_control.fault==CHASSIS_FAULT_SAMPLE && !chassis_control.running);
    input("@11 RUN HOLD\n");
    sample(179,0,0,true);
    ++bluetooth_uart_debug.overflow_count;
    Remote_Control_Task();
    assert(!chassis_control.running);
    input("@12 RUN HOLD\n"); // 残帧丢弃
    assert(!chassis_control.running);
    input("@13 RUN HOLD\n@14 STOP\n");
    assert(!chassis_control.running);
    grayscale_raw.valid=true; grayscale_raw.update_time_ms=tick;
    for(int i=0;i<8;++i) grayscale_raw.raw[i]=400;
    input("@15 CAL BLACK\n");
    assert(!grayscale.calibrated);
    tick+=300;
    for(unsigned n=0;n<33;++n){++grayscale_raw.frame_count;grayscale_raw.update_time_ms=tick;Module_Test_Grayscale_Capture_Task();}
    assert(module_test.black_captured && module_test.black[0]==400);
    for(int i=0;i<8;++i) grayscale_raw.raw[i]=2400;
    input("@16 CAL WHITE\n");
    tick+=300;
    for(unsigned n=0;n<33;++n){++grayscale_raw.frame_count;grayscale_raw.update_time_ms=tick;Module_Test_Grayscale_Capture_Task();}
    assert(grayscale.calibrated);
    char too_long[300]; memset(too_long,'x',sizeof too_long); too_long[299]=0;
    input(too_long); input("@17 RUN HOLD\n");
    assert(!chassis_control.running);
    input("@18 STATUS\n"); Remote_Control_Task();
    assert(strstr(output,"\"protocol\":2") && strstr(output,"\"kind\":\"control\""));
    FILE *fixture=fopen("build/host-tests/control_telemetry.json","w");
    assert(fixture); fputs(output,fixture); fclose(fixture);

    PID_t pid;
    PID_Init(&pid,1,1,0,300,250);
    for(int i=0;i<1000;++i) PID_Calculate_Bounded(&pid,0,1000,.01f,0,300,false);
    assert(pid.integral_output==0 && pid.output==300);
    PID_Calculate_Bounded(&pid,100,0,.01f,0,300,false);
    assert(pid.output==0); // 输出下限同样抗积分饱和
    PID_Init(&pid,0,1,0,300,250);
    for(int i=0;i<500;++i) PID_Calculate_Bounded(&pid,0,100,.01f,0,300,false);
    assert(pid.integral_output<=250.0f);
    PID_Calculate_Bounded(&pid,200,0,.1f,0,300,false);
    assert(pid.integral_output<250);
    PID_Init(&pid,0,0,1,300,250);
    PID_Calculate_Bounded(&pid,0,0,.01f,0,300,false);
    PID_Calculate_Bounded(&pid,0,100,.01f,0,300,false);
    assert(pid.derivative_output==0); // 目标阶跃不制造D冲击

    /* 简单一阶电机模型仅验证闭环连接和收敛，不代表真实电机参数。 */
    Chassis_Settings_t settings=chassis_control.settings;
    settings.base_speed=600;
    settings.target_yaw_deg=0;
    assert(Chassis_Control_Configure(&settings));
    sample(179,0,0,true);
    input("@19 RUN HOLD\n");
    float right=0,left=0;
    for(int i=0;i<2500;++i) {
        right+=(wheel_feedback.pwm_permille[0]*3.0f-right)*.1f;
        left+=(wheel_feedback.pwm_permille[1]*2.5f-left)*.1f;
        sample(179,(int)lroundf(right),-(int)lroundf(left),i%5==0);
    }
    assert(chassis_control.running && fabsf(right-600)<5 && fabsf(left-600)<5);
    input("@20 STOP\n");
    assert(chassis_control.speed_pid[0].integral_output==0 && chassis_control.speed_pid[1].integral_output==0);
    sample(169,0,0,true);
    assert(Chassis_Control_Set_Target(0));
    input("@21 RUN HOLD\n");
    float heading=-10;
    right=left=0;
    for(int i=0;i<3500;++i) {
        right+=(wheel_feedback.pwm_permille[0]*3.0f-right)*.1f;
        left+=(wheel_feedback.pwm_permille[1]*2.5f-left)*.1f;
        heading+=(right-left)*.05f*.01f;
        float raw=179+heading;
        if(raw>=180) raw-=360;
        sample(raw,(int)lroundf(right),-(int)lroundf(left),i%5==0);
    }
    assert(chassis_control.running && fabsf(heading)<1.5f);
    input("@22 STOP\n");
    sample(90,0,0,true);
    input("@27 ZERO CURRENT\n");
    assert(strstr(output,"CURRENT_YAW_ZEROED"));
    assert(chassis_control.yaw_zero_ready && chassis_control.yaw_deg==0 && chassis_control.settings.target_yaw_deg==0);
    sample(100,0,0,true);
    assert(fabsf(chassis_control.yaw_deg-10)<.01f);
    input("@28 TURN 90000\n");
    assert(fabsf(chassis_control.settings.target_yaw_deg-100)<.01f);
    tick+=251;
    input("@29 ZERO CURRENT\n");
    assert(strstr(output,"YAW_NOT_READY") && fabsf(chassis_control.yaw_deg-10)<.01f);
    sample(110,0,0,true);
    input("@30 ZERO\n");
    assert(!chassis_control.yaw_zero_ready); // 原稳定采样归零接口保留
    input("@31 ZERO CURRENT\n");
    assert(chassis_control.yaw_zero_ready && chassis_control.yaw_deg==0);
    test_line_track();
    test_gimbal();
    puts("PASS: zero/wrap, signed speed, correction direction, turn snapshot, atomic settings, timing, IMU/link stop, saturation, PI simulated convergence.");
    return 0;
}
