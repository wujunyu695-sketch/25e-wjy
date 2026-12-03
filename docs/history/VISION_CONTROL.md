> 2026-12-03更新：当前云台由 `gimbal_control` 负责角度闭环，旧上电旋转测试和module_test步进变量已移除。请以 [GIMBAL_CLOSED_LOOP_GUIDE.md](GIMBAL_CLOSED_LOOP_GUIDE.md) 为准；下文保留历史说明。

# 相机双轴追踪控制

## 文件分层
- component/controller/PID.h、PID.c：通用位置式PID，参照infantry的结构组织，独立实现。
- application/Gimbal/vision_control.h、vision_control.c：坐标处理、双轴PID、使能状态机、速度报文调度。
- component/Motor/EMM_motor.c：每通道独立地址、应答超时、反馈和组帧缓存。
- bsp/Src/bsp_motor_uart.c：两个独立UART绑定及DMA/FIFO。通道0为yaw，通道1为pitch。

## 当前状态
工程能编译；主机模拟测试通过。尚未进行双电机实机验证，PID参数为初始试验值。
main现在调用Vision_Init(NULL)、Vision_Task()，上电不启用追踪。旧Motor_Init/Task不再调用。
第二串口未指定，所以没有擅自增加引脚、DMA流或修改Cube配置。

## 接入第二串口
1. 在Cube选定已引出的第二路UART TX/RX，配置115200、8N1、收发模式。
2. 配置RX DMA为Circular，字节对齐、内存递增；开启UART和对应DMA中断，并确保各IRQ调用HAL处理函数。
3. 使用USART1 PB6/PB7控制yaw、USART2 PD5/PD6控制pitch；两条独立串口上的驱动地址均设为1。
4. 两台电机各自TX接对应MCU RX，RX接对应MCU TX，共地。TTL不可直接连接RS232电平接口。
5. 在main外设初始化区加入Cube生成的MX_USARTx_UART_Init()，然后Vision_Init(&huartX)。
   huartX是示意名字，必须换成实际句柄；也可先Vision_Init(NULL)，后Vision_Bind_Pitch_UART(&huartX)。
6. 完成配置后调用一次Vision_Set_Enabled(true)，检查返回true，开始输入真实相机帧。
   原来的Motor_Task与Vision_Task不能同时调用；不要额外绕过调度器发送报文。

## 相机输入接口
所有接口在主循环调用，不在串口中断调用PID或发送报文。相机接收协议尚未给出，暂未实现相机UART解包。
- 中心原点、右正上正：Vision_Update_Error(x_error, y_error, valid)。范围x[-320,320]、y[-240,240]。
- 左上原点：Vision_Update_Pixel(x, y, valid)。范围x[0,640)、y[0,480)，内部转换为(x-320,240-y)。
- 每个完整新相机帧调用一次。不要在while内反复输入同一旧坐标，否则会误认为相机一直在线。
- 丢失目标时调用Vision_Update_Error(0,0,false)。关闭追踪用Vision_Set_Enabled(false)，继续运行Vision_Task以发送零速。
- 中断中只缓存接收数据，主循环解析完整帧，再调用上述函数。

例：输入Vision_Update_Pixel(420,340,true)，差值(+100,-100)。初始Kp=0.03，输出yaw=+3 RPM、pitch=-3 RPM。
中心4像素死区输出零；最大速度10 RPM；200ms无新有效帧清零目标。零速命令仍受当前待应答请求和串口时序影响，
200ms是检测阈值，不是保证机械停止时间。通信彻底断开时，软件无法保证驱动收到停车命令。

## PID参数与方向
全部在vision_control.h中定义。默认Ki=Kd=0，先验证比例控制。
公式：error=target-feedback；P=Kp*error；I+=Ki*error*dt；D=Kd*(error-last_error)/dt。
算法按相机新帧时间间隔dt（秒）计算，首次微分为零，并设置积分限幅和饱和抗积分累加。
追踪层以feedback=-坐标差、target=0，使输出和坐标差同号。
输出是电机轴RPM，不是云台角速度；有减速机构时需按实际机构调参。
若某轴越转目标越远，将该轴DIRECTION从+1改为-1，验证图像误差绝对值持续减小。
相机中心坐标约定x向右为正、y向上为正，直接调用Vision_Update_Error，不减中心、不翻转y。
Vision_Update_Pixel仅用于左上原点的原始像素坐标，与中心坐标接口不能混用。
本实现按坐标差值处理，不做轨迹插值或目标预测。云台机械角度限位尚未实现，初测限制行程。

## 报文与应答
追踪任务先对两轴分别发送F3使能，收到成功应答后查询3A状态。
两轴确认就绪后，按20ms最小间隔提交F6速度命令，每200ms插入一次状态查询。
实际发送频率受驱动应答影响，不保证严格50Hz。每路仅一个待应答请求，两个串口互不阻塞等待。
F6格式：地址 F6 方向 速度高字节 速度低字节 加速度 00 6B。
例如yaw +3RPM：01 F6 00 00 03 01 00 6B；pitch -3RPM：02 F6 01 00 03 01 00 6B。
任一轴故障或应答超时，两轴不再提交非零速度；故障恢复后显式关闭再启用追踪。

## 观察变量与验收
- vision_control：像素差值、两轴目标RPM、两个PID分项、enabled/target_valid、axis_state、last_result。
- emm_motor_feedback：yaw反馈；emm_pitch_feedback：pitch反馈。
- motor_uart_debug、pitch_uart_debug：各串口最近收发字节。
- axis_state：0待使能、1待使能应答、2待查状态、3待状态应答、4就绪、5故障。
先验证上电不旋转和两个地址分别应答；再给单轴小误差，确认符号和目标转速；
然后验证回中心停止、输入失效和停止相机发送后目标归零；最后接入真实图像闭环整定。

## 主机模拟测试
测试源：tests/vision_host/test_vision.c，配套头文件仅用于主机，不参与固件构建。
编译PID.c、EMM_motor.c、vision_control.c和test_vision.c，头文件搜索路径优先tests/vision_host。
覆盖：PID饱和及复位、独立地址/反馈、方向、死区、相机超时、禁用停车、单轴失联导致双轴零速请求。
模拟测试不代表DMA配置或电机实物验证已通过。
