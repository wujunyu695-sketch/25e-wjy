> 2026-12-03更新：当前云台由 `gimbal_control` 负责角度闭环，旧上电旋转测试和module_test步进变量已移除。请以 [GIMBAL_CLOSED_LOOP_GUIDE.md](GIMBAL_CLOSED_LOOP_GUIDE.md) 为准；下文保留历史说明。

# 模块测试工程：Cube配置、接线与验证

> 更新于2026-12-02：当前版本上电执行yaw/pitch步进发送测试，底盘车轮保持停止；步进启动不再要求驱动反馈应答或状态查询成功。上位机STOP仍会停止底盘与云台。下文参数和接线以本版表格为准。

更新：2026-11-16。项目位置：D:/STM32-Project/motor-control。

左右轮定义已确认：PD12/PD13编码器的B通道为左轮，PA6/PA7编码器的A通道为右轮。数组顺序保持[0]=右轮、[1]=左轮，运行函数参数仍为(右轮A, 左轮B)。完整记录见WHEEL_CONFIGURATION.md。

当前依据为“STM32F407VET6 拓展板（修改版-四轮）(1).epro2”。旧版PA0/PA1 PWM和U28跳线说明作废；变更原因及完整对照见PCB_REVISION_FIX.md。

本版用于分别检查模块功能，不是整车循迹或视觉追踪程序。沿用BSP、component、application分层和中文注释。原步进协议和视觉PID仍在；主循环只运行Module_Test_Init/Task，不同时运行Motor_Task或Vision_Task。

## 当前默认行为：上电尝试持续慢转

烧录本版后，每次上电或复位等待约2秒：先尝试发送两台EMM V5步进驱动的使能命令；无论使能命令是否成功提交、驱动是否应答或状态是否正常，都会继续尝试发送持续速度命令（2RPM、加速度参数1）。yaw 和 pitch 驱动地址均为1，分别走 USART1 和 USART2 两条独立串口。车轮不自动启动，需由上位机明确启动。视觉代码保留，但不初始化、不调用。

两条独立串口都尝试发送地址1的使能和持续速度报文；当前不发送状态查询作为启动门槛。速度设为2RPM、加速度参数1。由于USART1和USART2是点对点独立线路，两台电机可以使用相同地址。速度模式会持续运行，不会自行停止。状态4仅表示速度报文已被HAL接受，不代表驱动收到、应答或电机实际转动；务必准备好上位机STOP或断开电机电源。

参数集中在application/ModuleTest/module_test.h：MODULE_TEST_START_DELAY_MS=2000，MODULE_TEST_YAW_SPEED_RPM=2，MODULE_TEST_PITCH_SPEED_RPM=2，MODULE_TEST_STEPPER_ACCELERATION=1。速度正负决定各自旋转方向；上位机STOP会发停止报文。持续速度模式不会自行停止，首次实测时请短时间观察，避免云台碰到机械限位或缠绕线束。底盘仅在明确收到行驶命令后运行，PWM仍是开环占空比，编码器继续每10ms采样。

参考的bsp_dcmotor仅启动已有定时器、读取ARR并设置CCR，没有PSC/ARR初始化；bsp_encoder也没有底盘PWM频率。因此1kHz是本次采用的测试值，不是从参考工程确认的原始频率。IOC和Core/Src/tim.c已同步改为TIM2 PSC=19、ARR=4199。

本版上电后会尝试令云台两轴持续慢转；是否实际转动仍取决于驱动是否收到命令、已使能且无故障，不能只凭HAL发送成功判断。底盘车轮保持停止。调试器写module_test.command=10可停止底盘与两台步进；上位机STOP也会发送两轴停止报文。stepper_axis=0/1分别选择yaw/pitch，写8停止所选轴。手动命令会取消所选轴的自动启动流程；重新上电/复位后会再次尝试启动云台。CPU停在断点不等于电机停止。

观察module_test.yaw_start_state和module_test.pitch_start_state：0等上电延时、1等待使能事务结束后发送速度（应答可成功、拒绝或超时）、2/3为旧版保留状态（本版不使用）、4速度报文已被HAL接受、5速度报文本地发送失败、6人工停止/接管。状态4不代表驱动已应答或实测转速正确，分别检查emm_motor_feedback和emm_pitch_feedback中的feedback_frame_count、reply、speed_rpm、speed_valid。若速度报文发出而应答丢失，电机可能仍持续运行；需用上位机STOP或断开驱动电源停止。

底盘观察wheel_feedback.pwm_permille[0/1]、continuous、count_per_10ms[0/1]。PWM输出成功不证明电机实际转动，需结合编码器变化或实物观察。步进观察emm_motor_feedback.last_action_reply及反馈时间戳。

## 1. 已生成的Cube配置

motor-control.ioc已由本机CubeMX 6.15.0读取并生成代码，使用已安装的F4 V1.28.3包。再次生成验证保留了USER CODE中的测试入口。如果Cube仍打开旧工程，重新打开磁盘上的ioc后再查看，避免保存旧界面覆盖新配置。

| 用途 | GPIO | Cube配置 | 参数 |
|---|---|---|---|
| yaw步进，地址1 | PB6 TX / PB7 RX | USART1 Asynchronous | 115200、8N1；RX DMA2 Stream2 Channel4，Circular |
| pitch步进，地址1 | PD5 TX / PD6 RX（板上D05 / D06） | USART2 Asynchronous | 115200、8N1；RX DMA1 Stream5 Channel4，Circular |
| JY61P | PB10 TX / PB11 RX | USART3 Asynchronous | 暂设115200、8N1；RX DMA1 Stream1 Channel4，Circular；必须匹配传感器设置 |
| 相机预留 | PC10 TX / PC11 RX | UART4 Asynchronous | 暂设115200；RX DMA1 Stream2 Channel4；本版不启动接收或解析 |
| 蓝牙预留 | PC12 TX / PD2 RX | UART5 Asynchronous | 暂设115200；RX DMA1 Stream0 Channel4；本版不启动接收或解析 |
| 轮电机A PWM | PA2 | TIM2 CH3 PWM Generation | PSC=19，ARR=4199，初始Pulse=0 |
| 轮电机B PWM | PA3 | TIM2 CH4 PWM Generation | 与CH3同频，独立占空比 |
| 轮电机A方向 | PE4 / PE5 | GPIO_Output | 推挽，无上下拉，初始Low；AIN1/AIN2 |
| 轮电机B方向 | PE3 / PE2 | GPIO_Output | 推挽，无上下拉，初始Low；BIN1/BIN2 |
| 编码器A | PA6 CH1 / PA7 CH2 | TIM3 Encoder Mode TI1 and TI2 | PSC=0，ARR=65535，输入不反相，Filter=6，No Pull |
| 编码器B | PD12 CH1 / PD13 CH2 | TIM4 Encoder Mode TI1 and TI2 | 同TIM3，不用GPIO EXTI |
| 编码器周期采样 | 不占GPIO | TIM6 Activated + Update IRQ | PSC=8399，ARR=99；抢占优先级4 |
| 灰度模拟输出 | PC0 | ADC1 IN10 | 12bit、Right、PCLK2/4、480 cycles；软件触发，单通道，不连续，无ADC DMA |
| 灰度地址 | PC1 / PC2 / PC3 | GPIO_Output | AD0 / AD1 / AD2，初始Low |
| 下载调试 | PA13 / PA14 | SYS Serial Wire | 保留SWD |

串口与各自RX DMA中断均为抢占优先级5、子优先级0，防止同一FIFO的生产者回调互相抢占。RX保留半满、全满和IDLE事件。

HSE沿用现有8MHz；PLLM=8、PLLN=336、PLLP=2，主频168MHz。APB1=42MHz，其定时器时钟84MHz。PLLQ由4修正为7，对应48MHz支路；本版未启用USB。

- PWM频率：84,000,000 / (19+1) / (4199+1) = **1,000Hz**。
- 采样周期：(8399+1) × (99+1) / 84,000,000 = **0.010秒**。
- TIM3/4由编码器脉冲驱动计数，TIM6由内部时钟驱动计时，它们的工作模式不同。

## 2. 板上接线位置

依据build/board-four-wheel.json的PAD_NET核对。接口编号是焊盘编号，不是照片上的左右顺序。板上A00、D02等对应PA0、PD2；AO1/BO1是动力输出网名。焊接和线序仍需检查实物。

| 模块 | 模块信号 | 板上接口 / GPIO |
|---|---|---|
| yaw步进 | RX / TX / GND | H5-1 PB6 / H5-2 PB7 / H5-10 GND |
| pitch步进 | U26-29 D05 / U26-28 D06；电机RX接D05，电机TX接D06，另接共地 | USART2；PD5 TX / PD6 RX | 与PA2/PA3 PWM分开 |
| 轮电机A电机线 | 两根电机线 | CN2-6 AO1 / CN2-1 AO2 |
| 轮电机A编码器 | A相 / B相 / 电源 / GND | CN2-4 PA6 / CN2-3 PA7 / CN2-5 5V / CN2-2 GND |
| 轮电机B电机线 | 两根电机线 | CN3-1 BO1 / CN3-6 BO2 |
| 轮电机B编码器 | A相 / B相 / 电源 / GND | CN3-4 PD12 / CN3-3 PD13 / CN3-5 5V / CN3-2 GND |
| U27 PWMA / AIN2 / AIN1 | 驱动模块引脚 | U27-9 PA2 / U27-10 PE5 / U27-11 PE4 |
| U27 BIN1 / BIN2 / PWMB | 驱动模块引脚 | U27-13 PE3 / U27-14 PE2 / U27-15 PA3 |
| 灰度 OUT / AD0 / AD1 / AD2 | 模拟输出和选址 | H5-8 PC0 / H5-7 PC1 / H5-6 PC2 / H5-5 PC3 |
| 灰度电源 / GND | 5V / GND | H5-9 / H5-10 |
| JY61P RX / TX / VCC / GND | 串口和供电 | U11-3 PB10 / U11-4 PB11 / U11-2 5V / U11-5 GND |
| 相机RX / TX | 预留 | U26-7 PC10 / U26-6 PC11 |
| 蓝牙RX / TX | 预留 | U26-4 PC12 / U26-5 PD2 |
| 外接模块共地 | GND | U26-37或39 |

已确认和待确认的边界：

1. **新版没有U28跳线。** U27 PWMA直连PA2，PWMB直连PA3。PA0/PA1转接到新增CN4的编码器端，本次未启用新增两轮。
2. **步进电机动力电源另接。** H5的5V不能作为默认步进动力电源，串口通信也不要求把该5V接入电机。
3. **尚无对应MG310 GMR型号的可靠六芯线序。** 上表是PCB定义，不能据此认定原装插头能直接插。编码器供电、输出电平、每圈计数待确认。
4. **灰度OUT接PC0前确认全工作范围不超过VDDA，通常约3.3V。** 手册的5V供电不证明OUT一定限幅3.3V，超过范围需要分压/缓冲。EN内部下拉，可悬空；ERROR暂不接。数组按CH1到CH8排列，左右顺序取决于安装方向。
5. **TB6612有逻辑电平裕量问题。** 网表U27 VCC=5V，东芝手册VIH最低为0.7×VCC=3.5V；MCU的3.3V不满足保证值。核实实物VCC，必要时隔离原5V后把逻辑VCC及STBY改为3.3V，或加合适的电平转换。不能把3.3V并接到原5V网上，VM电机电源也不能与逻辑VCC混淆。代码不能修复该硬件条件。
6. U26-38是3V3，**U2-38未连接**，不能混用。相机和蓝牙供电按型号确定。激光尚无型号/接口，本版未擅自分配。

## 3. 观察变量与含义

| 变量 | 含义 / 验收方法 |
|---|---|
| module_test.wheel_ready | TIM2/3/4/6是否启动成功，不代表接线已验证 |
| wheel_feedback.sample_count | 约每秒增加100次 |
| wheel_feedback.actual_interval_ms | 约10ms，暂停/单步调试会影响它 |
| wheel_feedback.count_per_10ms[0] / [1] | A/B轮增量，手转对应轮子应变化，反转符号应改变 |
| wheel_feedback.total_count[0] / [1] | 累计计数，可测量输出轴一圈的计数值 |
| wheel_feedback.counter[0] / [1] | TIM3/4原始16位CNT |
| wheel_feedback.pwm_permille | 有符号千分比占空比，100=10% |
| grayscale_raw.raw[0..7] | 八路ADC原始值，黑白表面应有明显差别 |
| grayscale_raw.frame_count / error_count | 完整八路帧数 / ADC采集错误数 |
| grayscale.normalized[0..7] | 校准后黑0、白1000 |
| grayscale.black_mask | 黑线位图，bit0代表CH1 |
| emm_motor_feedback / emm_pitch_feedback | 分别对应yaw/pitch的驱动反馈；检查各自的valid标志和更新时间 |
| sensor_uart_debug.received_bytes / error_count | JY61P接收字节数 / UART错误数 |
| jy61p_feedback.angle_deg[0..2] | 横滚、俯仰、偏航，单位度 |
| jy61p_feedback.angle_valid / checksum_error_count | 500ms内是否收到有效角度 / 校验错误数 |

上次CNT=1000，本次CNT=1020，则count_per_10ms=20，单位是**计数/10ms**。反向从1000变980就是-20。已处理跨65535回绕，要求每次10ms真实增量绝对值小于32768。

后续PID可以直接比较“目标每10ms计数”和“实际每10ms计数”。当前先验证PWM、方向、反馈，不启用速度PID。如果实测输出轴一圈为N个四倍频计数，RPM=每10ms计数×6000/N，N不能猜。

grayscale_raw.valid只代表采样流程成功，**不能自动识别传感器是否接上**；ADC悬空也会有数值。读取64位累计计数及多个字段的一致快照可调用BSP_Wheel_Get_Feedback。

## 4. 逐个测试

主循环已接入：

    Module_Test_Init();
    while (1) {
        Module_Test_Task();
    }

### 编码器与PWM

当前上电默认自动持续运行；若要改为单轮定时测试，可在初始化后的USER CODE区调用以下接口，调用会取消底盘自动启动。先停止再手转轮子看计数，确认两路对应和方向，动力测试架空轮子：

    Module_Test_Wheel_Run(100, 0, 1000);  // A轮10%，B轮停止，1000ms后停
    // Module_Test_Wheel_Run(0, -100, 1000); // 单独测试B轮反向
    // Module_Test_Wheel_Stop();             // 立即停止

限制±300千分比、最长5000ms，到期由TIM6中断停止。**不能把启动函数放到while中每轮调用**，否则持续刷新截止时间。暂停调试前先停车，CPU暂停时不能依靠软件计时停止电机。

上述时间限制仅适用于Module_Test_Wheel_Run。持续接口Module_Test_Wheel_Run_Continuous(200, 200)只需调用一次，直到显式停止或新命令覆盖，仍限制占空比在±30%内。上电流程使用持续接口。

低占空比时不转并不证明代码错误：先量PA2/PA3和U27 PWMA/PWMB处的1kHz波形（默认高电平约200微秒、周期1毫秒），再查VM、共地、控制输入和焊接，再逐步调占空比。A/B还没有强行指定左右轮。

### 用调试变量发一次命令

调试器展开module_test，**先改参数，最后写command**，主循环消费后清零。暂停时写完再恢复运行。last_result=0表示软件请求成功，不等于电机已完成动作。

| command值 | 操作 | 相关参数 |
|---|---|---|
| 1 | 两轮定时运行 | motor_a_pwm_permille、motor_b_pwm_permille、wheel_duration_ms |
| 2 | 两轮停止 | 无 |
| 3 | 保存当前八路黑色基准 | 全部探头放在同一黑色平面上，等数据稳定 |
| 4 | 保存当前八路白色基准 | 换白色平面；两组都有后自动校准 |
| 5 | 步进使能 | stepper_axis：0=yaw；1=pitch |
| 6 | 步进失能 | 同上 |
| 7 | 步进相对位置测试 | stepper_axis、stepper_pulses；默认160，限±320；5RPM、加速度参数1 |
| 8 | 停止所选步进 | stepper_axis |
| 9 | 两轮持续运行 | motor_a_pwm_permille、motor_b_pwm_permille；忽略wheel_duration_ms |
| 10 | 停止两轮及两台步进 | 取消待执行的自动启动；步进停止报文仍需串口通信正常 |

last_result：0成功、1忙、2参数/校准无效、3串口发送失败。忙时等前一应答或超时后重发；也可先把stepper_poll_enabled=false，避免自动查询占用串口。执行结果看对应电机的last_action_reply、last_action_status及位置反馈。

灰度校准差值小于50个ADC计数会拒绝，防止把同一表面或悬空噪声当黑白基准。校准仅存RAM，复位后重新采集，或调用Grayscale_Set_Calibration传入实测数组。改变安装高度后重新校准。

### JY61P

USART3暂设115200，必须匹配模块实际波特率。接收维特标准主动输出11字节帧，支持分包、粘包、校验和重同步。不自动发送修改配置命令，不是Modbus解析器。

received_bytes为0：查PB11是否接模块TX、供电、共地和波特率；有字节但校验失败：查波特率、电平和协议；角度帧正常后手动倾斜观察。加速度/角速度先保留有符号原始值，未确认量程时不冒充物理单位。相机、蓝牙本次不测试。

## 5. 文件分层

| 位置 | 职责 |
|---|---|
| Core | Cube生成初始化与中断入口 |
| bsp/Inc、bsp/Src | PWM/编码器硬件、灰度采集、UART DMA/FIFO、统一HAL回调 |
| component/Motor | 原Emm协议与编码器回绕差分 |
| component/Grayscale | 校准、归一化、滞回 |
| component/IMU | 标准姿态协议解析、过期判断 |
| application/ModuleTest | 独立测试入口和调试命令 |
| application/Gimbal | 原视觉PID，保留，本版不调用 |
| tests/modules_host | 主机逻辑测试，不等于硬件测试 |

修正原步进DMA回调在全满后下一轮半满、没有IDLE时跳过数据的问题。仍需及时处理中断和消费FIFO；长时间屏蔽中断导致DMA覆盖后，无法找回旧数据。

## 6. 验证与资料边界

- 实际执行CubeMX生成和再次生成，确认USER CODE入口保留。
- ARM GCC/CMake生成build/Debug/motor-control.elf。
- tests/modules_host/run_tests.ps1检查计数器回绕、PWM限幅/停车、灰度采集/校准、DMA连续回绕/溢出、姿态分包/校验/过期及原视觉步进回归。
- 本次新增持续运行超过一分钟、手动停止不重启、使能/状态/速度报文顺序、应答超时/拒绝/保护/发送失败及排队失能测试；全部主机测试通过，硬件运行仍待实测。
- 未烧录本版，未声称模块已实测正常。MG310线序、供电/电平、每圈计数和相机/蓝牙协议仍待确定。
- 修改前源码/配置备份：backups/before_module_test_20261112_224429.zip；不含完整Drivers和build。
- 持续运行改动前备份：backups/before_continuous_motor_test_20261112_232241.zip。

依据：感为手册第5~10页；PCB PAD_NET；CubeMX本机F407数据库、生成代码与HAL源码；维特官方WitStandardProtocol_JY901仓库Arduino/Arduino_sdk/wit_c_sdk.c及REG.h；东芝TB6612FNG手册第5页。在线核对材料在build/module_setup，应用代码没有直接复制厂商SDK实现。
