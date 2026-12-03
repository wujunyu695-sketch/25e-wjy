# 四轮修改版PCB：底盘PWM引脚修正

日期：2026-11-14。
唯一适用板文件：D:/Desktop/STM32F407VET6 拓展板（修改版-四轮）(1).epro2。

## 已确认的原因

此前项目使用旧版PCB的引脚分配。新版U27的PWMA（模块9针）改接PA2，PWMB（模块15针）改接PA3，并删除U28跳线排针。旧代码在PA0/PA1输出PWM，同时将PA2/PA3用于USART2，和新版硬件不匹配。

因此，此前“PA0上有PWM”只能证明旧代码运行，不能证明新版驱动收到PWM。此前对U28跳线的检查建议不适用于这份PCB。用户报告B轮能转，但其具体原因未实测定位，不能归因于已收到正确PWM。

## 当前两台电机的正确配置

| 功能 | A轮：CN2 / U27 A通道 | B轮：CN3 / U27 B通道 |
|---|---|---|
| PWM | PA2，TIM2_CH3 → U27-9 PWMA | PA3，TIM2_CH4 → U27-15 PWMB |
| 方向输入1 | PE4 → U27-11 AIN1 | PE3 → U27-13 BIN1 |
| 方向输入2 | PE5 → U27-10 AIN2 | PE2 → U27-14 BIN2 |
| 编码器A相 | PA6，TIM3_CH1，CN2-4 | PD12，TIM4_CH1，CN3-4 |
| 编码器B相 | PA7，TIM3_CH2，CN2-3 | PD13，TIM4_CH2，CN3-3 |
| 编码器电源端 | CN2-5：5V；CN2-2：GND | CN3-5：5V；CN3-2：GND |
| 动力输出 | CN2-6 AO1；CN2-1 AO2 | CN3-1 BO1；CN3-6 BO2 |

针号按PCB焊盘编号，不是照片左右顺序。电机原装线序及电压应按实际型号确认。

TIM2仍为84MHz定时器时钟、PSC=19、ARR=4199，对应1kHz。启动后CCR3=CCR4=840，对应20%。初始化先输出0，上电约2秒后持续转动。方向输出为PE4/PE3高、PE5/PE2低。TIM3/TIM4编码器配置和TIM6每10ms采样保持原行为。

## 其他接口的变化

- PB6/PB7的USART1地址1步进控制继续启用，上电启动逻辑不变。
- PA2/PA3继续用于底盘PWM，不得接第二台步进串口。
- 新版U3是新增的第二块TB6612，不再是旧版的pitch串口接口。
- 新增U3驱动：PWMA=PE13、AIN1=PB0、AIN2=PB1；PWMB=PE14、BIN1=PB12、BIN2=PB15。本次仅核对，未启用这两台新增电机。
- 新增CN4编码器接PA0/PA1，CN1编码器接PC6/PC7。本次未初始化这些新增编码器；PA0/PA1已从旧PWM配置释放。
- 相机UART4 PC10/PC11、蓝牙UART5 PC12/PD2继续预留，视觉应用不调用。

## 2026-12-02：pitch步进串口重新分配

为保留PA2/PA3底盘PWM，同时连接两台独立TTL步进驱动，USART2改用未占用的PD5/PD6：PD5（板上D05）为MCU TX，PD6（板上D06）为MCU RX。当前板网表将这两个GPIO引出到U26：U26-29=D05、U26-28=D06。

pitch驱动TX接D06，pitch驱动RX接D05，并与STM32共地；驱动地址设为2。Cube配置为USART2异步115200、8N1，USART2 RX使用DMA1 Stream5 Channel4循环接收。yaw继续使用USART1 PB6/PB7，地址1。该串口调整保留摄像头UART4、蓝牙UART5和JY61P USART3。

## 烧录后检查

使用build/Debug/motor-control.elf重新烧录。当前只是改工程和编译，不等于板内程序已经更新。

1. 架空轮子，上电运行约2秒。
2. 在PA2和U27的PWMA处测量；两端应有同样PWM。PA3和PWMB同理。不再测PA0/PA1判断这两路电机PWM。
3. 示波器应显示约1ms周期、200us高电平。万用表直流档可能读到约0.66V的平均值，取决于仪表。
4. 观察wheel_feedback.count_per_10ms[0/1]；只代表每10ms的编码器增量，未换算为RPM。
5. module_test.command=10停止两轮及已绑定的yaw；不会尝试向未绑定的pitch发送命令。

依据是新版PCB的PAD_NET记录与TB6612模块符号引脚定义；未以旧文件的器件编号或猜测连线代替核对。解析结果保存在build/board-four-wheel.json。
