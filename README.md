# 25e-wjy · STM32 智能小车与双轴云台

基于 STM32F407 的双轮底盘、八路灰度循迹、JY61P 航向反馈和 Emm V5 双轴云台项目，配套 Windows 蓝牙串口调参软件 MotorConsole。此版本整理于 2026-12-08，接线依据当前固件源码；用户确认实物接线与代码一致。

## 当前功能

- 底盘：左右轮编码器采样、速度 PID、航向 PID、目标航向与相对转角控制。
- 循迹：黑白校准、八路黑度加权位置、五次曲线平滑、拐角识别、转弯及转后找线。
- 云台：Yaw/Pitch 独立串口，驱动位置反馈闭环，目标角度、相对角度、限时慢转、软件置零、机械原点记录和上电回零。
- 上位机：调试/标定与实际应用模式、参数回读、曲线、CSV、电脑参数草稿、停止和 STM32 软件复位。
- 视觉相关源码保留，但当前主循环没有启用旧 Vision_Task/Motor_Task；不要同时用旧任务控制云台串口。

**启动行为：** 底盘初始化停车，不自动行驶。云台约 2 秒后读取驱动原点配置；已经启用机械原点/上电回零的轴可能自动回零并保持 0°。未启用时请求停止。不能将旧文档的“上电双轴持续慢转”视为当前行为。

## 硬件与接线

主控配置为 STM32F407，项目 ST-Link 配置注明 STM32F407VET6。外部晶振配置为 8 MHz，系统时钟 168 MHz。需要双通道直流电机驱动与编码器、无 MCU 八路模拟复用灰度模块、JY61P、支持串口透传的蓝牙模块，以及两套兼容 Emm V5 串口协议的云台驱动。

### 串口

所有下表串口均配置为 **115200、8 数据位、无校验、1 停止位**。TX 接对方 RX，RX 接对方 TX，各模块与 MCU 共地。

| 模块 | 外设 | STM32 TX → 模块 RX | STM32 RX ← 模块 TX | 说明 |
|---|---|---|---|---|
| Yaw 驱动 | USART1 | PB6 | PB7 | 驱动地址 1 |
| Pitch 驱动 | USART2 | PD5 | PD6 | 独立线路，驱动地址也为 1 |
| JY61P | USART3 | PB10 | PB11 | 航向/姿态反馈 |
| 蓝牙透传 | UART5 | PC12 | PD2 | Windows 配对后选择串口 COM |
| 预留串口 | UART4 | PC10 | PC11 | 外设已初始化，当前主循环未启用视觉控制 |

依据：[usart.c](Core/Src/usart.c)、[module_test.c](application/ModuleTest/module_test.c)。串口逻辑引脚不能直接接 RS232 电压；实际模块供电、电平转换及电机动力电源按硬件规格接入，代码不能确定其额定电压。

### 底盘电机与编码器

| 信号 | 右轮 / A 通道 / 数组下标 0 | 左轮 / B 通道 / 数组下标 1 |
|---|---|---|
| PWM | PA2 / TIM2_CH3 → PWMA | PA3 / TIM2_CH4 → PWMB |
| 方向 IN1 | PE4 → AIN1 | PE3 → BIN1 |
| 方向 IN2 | PE5 → AIN2 | PE2 → BIN2 |
| 编码器 A | PA6 / TIM3_CH1 | PD12 / TIM4_CH1 |
| 编码器 B | PA7 / TIM3_CH2 | PD13 / TIM4_CH2 |

PWM 为 1 kHz，TIM6 每 10 ms 采样编码器。速度单位是**编码器四倍频计数/10 ms**，不是 RPM。当前闭环编码器方向系数右 +1、左 -1，输出方向系数均 +1；接线或机械安装变化后应重新确认。动力线接电机驱动输出，不接 MCU 引脚。

依据：[main.h](Core/Inc/main.h)、[tim.c](Core/Src/tim.c)、[bsp_wheel.c](bsp/Src/bsp_wheel.c)、[chassis_control.h](application/Chassis/chassis_control.h)。

### 八路灰度与下载接口

| 模块信号 | STM32 引脚 | 作用 |
|---|---|---|
| 灰度模拟输出 | PC0 / ADC1_IN10 | 八路复用模拟量输入 |
| AD0 | PC1 | 通道选择最低位 |
| AD1 | PC2 | 通道选择中间位 |
| AD2 | PC3 | 通道选择最高位 |
| ST-Link SWDIO | PA13 | SWD 下载/调试 |
| ST-Link SWCLK | PA14 | SWD 时钟 |
| ST-Link GND | GND | 共地 |

AD2:AD1:AD0 为 000 时选 CH1，111 时选 CH8；通道号不自动等同于探头从左到右的物理顺序，上位机中需要确认映射。灰度输入必须满足 ADC 输入范围。当前 OpenOCD 配置不要求接 NRST。

## 代码结构与运行逻辑

```text
Core/                    CubeMX 初始化、main、中断入口
bsp/                     电机/传感器/蓝牙串口、PWM、编码器、灰度采集
component/               Emm 协议、JY61P、灰度算法、遥控协议、PID/五次曲线
application/Chassis/     底盘航向与速度闭环
application/LineTrack/   循迹状态机
application/Gimbal/      当前云台闭环及保留的旧视觉逻辑
application/ModuleTest/  模块初始化、采集和云台调度
application/RemoteControl/ 命令执行、模式、遥测、心跳
tools/bluetooth_console/ Python/Tk 上位机源码及测试
tests/                   C 主机模拟测试
docs/history/            历史设计与调试记录
```

`main()` 初始化 HAL、时钟、GPIO、DMA、串口、ADC 和定时器，然后执行 `Module_Test_Init()`、`Remote_Control_Init()`。主循环持续调用 `Module_Test_Task()` 与 `Remote_Control_Task()`；当前不使用 RTOS。

1. 模块任务扫描灰度、处理 JY61P 帧、执行模块命令，并调用唯一的 `Gimbal_Task()`。
2. 遥控任务处理 UART5 FIFO 中按换行分帧的命令，执行模式/参数/运动请求，调度底盘与循迹，发送 ACK 和遥测，检查失联。
3. 底盘将航向误差转换为左右轮速度差，再由两轮独立速度 PID 输出 PWM；速度反馈来自 10 ms 编码器增量。
4. 循迹使用 `黑度=1000-归一化灰度`，由加权位置计算纠偏角，经死区、限幅和五次平滑后叠加到基准航向；拐角阶段执行减速、前移、转弯和找线状态转换。
5. 云台由驱动累计位置计算角度误差，位置 PID 输出电机 RPM，通过 Emm `0xF6` 速度命令执行。每轴独立状态机，每条串口同时只有一个待应答请求；收到新位置才计算 PID，目标查询周期 20 ms，实际受应答延迟影响。

云台默认 Kp=0.20、Ki=Kd=0，最高 5 RPM，死区 0.5°，传动比 1，方向 +1；Yaw 软件范围 ±180°、Pitch ±90°。这些是软件默认值，并不代表机构的安全机械行程。速度命令为整数 RPM，小于 1 RPM 的非零控制输出受到量化影响。

底盘默认参数见 `application/Chassis/chassis_control.h`，循迹参数见 `application/LineTrack/line_track.h`；以源码和板端回读为准。当前底盘基础速度宏为 650，而实际应用模式 BASE 命令允许范围为 1～500，使用时应显式应用适合当前模式的参数，不要把各模式默认值视为相同。

## 编译与烧录

依赖：CMake ≥ 3.22、Ninja、GNU Arm Embedded 工具链（`arm-none-eabi-gcc`），烧录使用 OpenOCD 与 ST-Link。将工具加入 PATH，在仓库根目录执行：

```powershell
cmake --preset Debug
cmake --build --preset Debug
openocd -f stm32f407_stlink.cfg -c "program build/Debug/motor-control.elf verify reset exit"
```

烧录命令会复位并运行固件，包括已配置的上电机械回零。先确认运动空间和动力控制条件。CubeMX 配置为 `motor-control.ioc`；重新生成代码后检查自定义 BSP 和应用调用是否保留。

## 蓝牙调参软件

### 源码启动与打包

使用带 Tkinter 的 Python 3.10 或更新版本，在仓库根目录执行：

```powershell
python -m venv .venv
.\.venv\Scripts\python -m pip install -r tools/bluetooth_console/requirements.txt
.\.venv\Scripts\python tools/bluetooth_console/app.py
```

依赖锁定在 `requirements.txt` 和 `requirements-build.txt`。Windows 打包：

```powershell
.\.venv\Scripts\python -m pip install -r tools/bluetooth_console/requirements-build.txt
Push-Location tools/bluetooth_console
..\..\.venv\Scripts\python -m PyInstaller --noconfirm MotorConsole.spec
Pop-Location
```

输出为 `tools/bluetooth_console/dist/MotorConsole/`。必须复制整个目录，包括 `_internal`，不能只复制 EXE。已打包版本通过仓库 Releases 分发；优先使用与当前源码配套构建的版本。

### 连接与使用顺序

1. Windows 配对蓝牙模块，确认设备提供串口 COM；仅提供 BLE 特征且没有 COM 的设备不能直接使用本软件。
2. 启动软件，选择 COM 和 115200，连接后确认收到板端遥测与 ACK；串口打开不等于协议已连通。
3. 在调试/标定模式停车完成灰度黑白参考采集、探头左右映射确认及 IMU 归零。
4. 底盘页面应用 PID 和目标，检查回读，再启动低速测试；循迹页面配置规则、基础速度和加权纠偏参数。
5. 云台页面打开角度环窗口，分别选择 Yaw/Pitch，读取板端参数，先确认限位，再尝试小角度相对运动，检查角度和速度曲线。
6. “当前角度设零”只改变软件坐标；“记录机械零点并启用上电回零”会写驱动原点配置，之后上电可能自动运动。目标角度只保存在 RAM，不会改写机械原点。
7. 实际应用模式使用板端已应用参数，限制调试操作。切换模式需停车并等待应答；实际应用模式仍需要蓝牙心跳。
8. CSV 保存收到的遥测样本；电脑 JSON 草稿加载后仍需手动应用。多数板端参数与校准存在 RAM，复位后需重新应用。“写入工程默认 PID”修改源文件，仍需重新编译和烧录。

### 协议与故障行为

请求格式为 `@序号 命令\n`，序号用于匹配 JSON ACK；运动启动应答仅表示接受请求，实际状态看遥测。例如：

```text
@1 STATUS
@2 PING
@3 GIMBAL 0 CONFIG 200,0,0,5000,500,-180000,180000
@4 GIMBAL 0 TARGET 10000
@5 GIMBAL 1 REL -5000
@6 STOP
```

云台轴号 0=Yaw、1=Pitch；上述目标 10000 表示 10°，相对 -5000 表示 -5°。CONFIG 依次为 Kp、Ki、Kd、速度上限、死区、角度下限、角度上限，均使用千分数。完整解析以 `component/Remote/remote_protocol.c` 与电脑端 `protocol.py` 为准。

上位机约每 250 ms 发心跳；用户发起的运动在约 1500 ms 心跳超时后请求停止，恢复通信不会自动继续。驱动保存的上电回零/保持与用户运动的心跳要求不同。云台位置过期 200 ms、状态过期 600 ms 时进入停止/故障处理。软件停止依赖 MCU 与通信正常，断线时不能保证驱动已停，应保留动力断电手段。

STM32 软件复位会先等待双轴停止 ACK，最长约 700 ms；未确认停止会拒绝复位。复位不是驱动断电，也不会保留 RAM 调参。

## 验证

先在仓库根目录运行两个 C 主机测试脚本，生成 `build/host-tests/` 内的遥测样本；Python 测试依赖这些样本。然后在上位机目录执行：

```powershell
python -m unittest test_console test_gimbal test_ui
```

C 主机测试入口为 `tests/modules_host/run_tests.ps1` 和 `run_remote_tests.ps1`。脚本当前使用原开发电脑 CLion 的 GCC 绝对路径；其他电脑先将 `$compiler` 改为本机原生 GCC 路径，不能使用 Arm 交叉编译器运行主机测试。

本次整理的实际验证结果见 [发布检查记录](docs/RELEASE_CHECK.md)。编译/模拟测试不等于实车完成校准、PID 整定或机械限位验收。

## 文档与第三方代码

[云台说明](docs/history/GIMBAL_CLOSED_LOOP_GUIDE.md)、[双模式循迹说明](docs/history/DUAL_MODE_TRACK_GUIDE.md)、[底盘 PID](docs/history/CHASSIS_PID_GUIDE.md) 保留了详细设计过程。`docs/history/` 是历史记录，可能包含旧绝对路径、旧 EXE 目录及已被替换的行为；当前接线和启动说明以本 README 与源码为准。

仓库包含工程所需 HAL/CMSIS 及其原始许可文件；这些第三方组件按各自许可使用。未为项目自有代码额外声明开源许可证。厂商安装包、下载缓存、重复示例、历史构建目录和电脑运行环境未纳入源码仓库。

## 2026-12-08 同步说明

同步当前工作工程的固件、蓝牙上位机、测试与调试工具，包括 USART IDLE 中断竞态修复、通信恢复及当前控制配置。详情见 [本次检查记录](docs/SYNC_20261208.md)。

12月7日左轮试调参数仅为实机试验记录，用户反馈整体效果不如原参数，未将候选参数写成源码默认值；不要将测试报告解释为最终整定完成。
