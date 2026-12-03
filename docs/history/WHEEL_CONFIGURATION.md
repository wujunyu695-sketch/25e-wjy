# 当前底盘电机配置记录

> 2026-11-16后续更新：无线串口应用已接入main，上电先停止，收到上位机RUN后运动。下文的2秒自动启动描述是原ModuleTest逻辑，已由Remote_Control_Init取消；引脚、PWM频率、左右轮下标不变。参见BLUETOOTH_CONSOLE_GUIDE.md。

日期：2026-11-16。依据当前motor-control.ioc、Core/Src/tim.c、Core/Inc/main.h、bsp/Src/bsp_wheel.c，以及PCB_REVISION_FIX.md中已核对的四轮修改版PCB连线。

## 左右轮与引脚

用户指定PD12/PD13所在电机为左轮，另一台为右轮。下面是项目配置记录，不代表本次重新测量了引脚波形。

| 项目 | 左轮 | 右轮 |
|---|---|---|
| 驱动通道与插座 | U27 B通道 / CN3 | U27 A通道 / CN2 |
| 动力输出 | BO1、BO2 | AO1、AO2 |
| PWM | PA3，TIM2_CH4 → PWMB | PA2，TIM2_CH3 → PWMA |
| 方向输入1 | PE3 → BIN1 | PE4 → AIN1 |
| 方向输入2 | PE2 → BIN2 | PE5 → AIN2 |
| 编码器A相 | PD12，TIM4_CH1 | PA6，TIM3_CH1 |
| 编码器B相 | PD13，TIM4_CH2 | PA7，TIM3_CH2 |
| 软件数组下标 | 1，WHEEL_LEFT | 0，WHEEL_RIGHT |
| 10ms增量 | wheel_feedback.count_per_10ms[1] | wheel_feedback.count_per_10ms[0] |
| PWM命令参数 | module_test.motor_b_pwm_permille | module_test.motor_a_pwm_permille |

PCB焊盘编号：左轮CN3的1=BO1、6=BO2、4=PD12、3=PD13、5=5V、2=GND；右轮CN2的6=AO1、1=AO2、4=PA6、3=PA7、5=5V、2=GND。编号不等于从任意照片角度看到的左右顺序；5V/GND为编码器供电端，动力线接驱动桥输出。

## PWM与方向

TIM2时钟84MHz，PSC=19，ARR=4199，向上计数，PWM模式1，高电平有效。

频率=84000000/((19+1)*(4199+1))=1000Hz，周期1ms。

启动默认两轮均为+200千分比，即20%；CCR3=CCR4=840，高电平时间200微秒。初始化时PWM为0，启动流程等待约2秒后持续输出。当前接口允许-300至+300千分比，即幅值最多30%；超限会返回失败。

| 命令 | 右轮PE4/PE5 | 左轮PE3/PE2 | PWM |
|---|---|---|---|
| +200 | 高/低 | 高/低 | 20% |
| -200 | 低/高 | 低/高 | 20% |
| 0 | 低/低 | 低/低 | 0% |

表格描述各轮收到对应命令时的输出，两轮可分别给不同的命令。方向GPIO为推挽输出、无上下拉，初始化低电平；PWM引脚使用AF1。

正负号当前仅定义电气转向，未校准为整车前进/后退。左右轮镜像安装时，不能据此假定同时+200就直行；编码器的正负方向同样尚未统一。

## 编码器与采样

右轮TIM3、左轮TIM4均为TI12编码器模式，PSC=0，ARR=65535，输入DirectTI、DIV1、Filter=6、非反相；GPIO使用AF2、无上下拉。HAL_TIM_Encoder_Start以TIM_CHANNEL_ALL启动两路。软件用当前CNT减上次CNT并修正16位回绕，正常每次实际增量绝对值应小于32768。

TIM6时钟84MHz，PSC=8399，ARR=99，每10ms进入采样中断一次，读取两路编码器。count_per_10ms为有符号增量，total_count为累计计数；尚未换算为RPM，底盘当前没有启用速度PID。

调试暂停时TIM3/4/6冻结，TIM2 PWM未冻结；CPU暂停不等于停止电机。调试暂停附近的数据不用于速度稳定性判断。

## 接口约定

bsp_wheel.h新增Wheel_Index_e：WHEEL_RIGHT=0、WHEEL_LEFT=1。反馈结构体和现有函数参数顺序保持原顺序；主循环调用Module_Test_Wheel_Run_Continuous(右轮PWM千分比, 左轮PWM千分比)。调试监视推荐继续用[0]/[1]，避免依赖调试器是否保留枚举常量符号。

本次只增加命名与注释，没有改变PWM、方向、采样行为，也没有烧录板子。
