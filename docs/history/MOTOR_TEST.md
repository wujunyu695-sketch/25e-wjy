# 电机测试与代码分层

代码命名、分区注释和目录参考 D:/Desktop/infantry；不移植其CAN、RTOS或其他电机协议。

## 目录
- bsp/Inc、bsp/Src：bsp_motor_uart，负责USART1发送、循环DMA接收、FIFO和错误恢复。
- component/Motor：EMM_motor，负责Emm V5报文、字节流解析、应答和200ms超时。
- application/Motor：motor_control，负责上电状态机、人工测试、角度换算和反馈轮询。

## 主循环
```c
Motor_Init();
while (1) {
    Motor_Task();
}
```
上电等待2秒、使能并确认后，自动以10RPM、档位1持续CW转动。复位将再次启动。
暂停MCU或串口断线不会停止驱动，当前没有通信看门狗停机。

## 应用接口
- Motor_Enable(true/false)：使能/失能。
- Motor_Set_Speed(10, 1)：持续速度；负值反转，零值减速停止。
- Motor_Move_Relative(18.0f, 10, 1)：相对位置。
- Motor_Move_Absolute(18.0f, 10, 1)：当前零点下的绝对位置。
- Motor_Stop()：立即停止。
- Motor_Zero_Position()：静止时清零坐标。
- Motor_Feedback()：读取反馈。

命令应在主循环事件中调用一次，不能连续无等待执行所有接口；EMM_BUSY表示已有请求待应答。
EMM_OK表示本地发送成功，驱动接受和实际到位需分别判断。

## 驱动配置
PB6/TX->R/A/H，PB7/RX<-T/B/L，GND共地，TTL硬件配置，驱动独立供电。
UART_FUN、115200、地址1、校验0x6B、Response=Receive或Both、S_Vel_IS=Disable。
位置默认1.8度电机、16细分，即3200命令脉冲/圈；反馈编码器为65536计数/圈，两者不同。

## Monitor
直接选择全局结构 emm_motor_feedback，无需解引用。
- position_deg：累计角度，度。
- speed_rpm：实际转速，RPM。
- enabled / stalled / protection：使能、堵转、保护。
- feedback_frame_count / command_timeout_count：有效反馈计数、超时计数。
- position_update_time_ms / speed_update_time_ms / status_update_time_ms：最近更新时间。
- last_action_reply：最近动作结果；2成功、3拒绝、4超时。

motor_uart_debug记录原始收发；motor_test为调试命令入口。
motor_test.command：1使能、2失能、3相对位置、4绝对位置、5停止、6清零。
先改angle_deg、speed_rpm、acceleration，最后写command。运动失败不自动重发。
旧版本变量名及地址表不再作为配置依据；重新加载当前ELF获取符号地址。

## 验证范围
ARM构建和主机协议测试通过；覆盖使能/位置/速度报文、拆帧/连帧、反馈换算、状态位、拒绝、超时及停止抢占。
重构后尚未做实机回归；重新烧录后确认转速约10RPM、位置每秒约变化60度、反馈计数增加且超时不持续增长。
