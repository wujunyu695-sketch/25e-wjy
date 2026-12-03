> 2026-12-02：当前版本请阅读 [DUAL_MODE_TRACK_GUIDE.md](DUAL_MODE_TRACK_GUIDE.md)，使用 tools/bluetooth_console/dist_modes_20261202/MotorConsole/MotorConsole.exe 和新编译的 build/Debug/motor-control.elf。以下为旧版记录，勿按旧EXE路径启动。

# 无线串口上位机：使用与实现

日期：2026-11-16。第一版是模块调试软件，不是整车自动循迹程序。

## 1. 交付与当前行为

- Windows软件：tools/bluetooth_console/dist/MotorConsole/MotorConsole.exe。运行时保留旁边的_internal目录，复制时复制整个MotorConsole文件夹。
- 软件源码：tools/bluetooth_console/app.py；电脑协议辅助：protocol.py。
- 配套固件：build/Debug/motor-control.elf。本次编译完成，未烧录。
- 自2026-12-02起，上电2秒后yaw/pitch步进轴自动进入2RPM低速测试，底盘车轮保持停止；上位机STOP会停止底盘和云台两轴。车轮仍由上位机明确启动。主循环依次调用Module_Test_Task与Remote_Control_Task。
- 原来的ModuleTest测试接口保留。新遥控心跳保护针对REMOTE_RUN启动的运动，不应再同时用GDB命令9或其他应用直接接管轮子。

## 2. 接线与连接

| 模块 | STM32 TX接模块RX | STM32 RX接模块TX | 当前格式 |
|---|---|---|---|
| 蓝牙 UART5 | PC12 | PD2 | 115200，8N1 |
| JY61P USART3 | PB10 | PB11 | 115200，8N1 |

模块与STM32共地，供电及电平按实际模块确认。电脑直接蓝牙配对后，本版选择Windows提供的COM口；不要求另加USB接收模块。如果该蓝牙设备只提供BLE服务、不提供串口，不能仅靠选择COM连接，本版没有实现BLE服务/特征适配。按用户要求，暂不锁定模块型号。

1. 烧录当前配套ELF后正常运行，不要暂停CPU。停止Monitor采集并退出调试会话。
2. Windows配对蓝牙，确定它提供的串口号。
3. 双击MotorConsole.exe，刷新并选择COM口，默认115200，点击连接。
4. 先确认有板端遥测与STATUS应答；仅“串口打开”不代表板端协议可用。
5. 观察右轮=数组[0]/PA6、PA7，左轮=数组[1]/PD12、PD13。编码器保留原始方向，尚未统一正负。
6. JY61P无有效角度时显示缓存提示，不把旧角度当在线数据。

## 3. 用户所说的“机械调零”：左右轮开环补偿

这里不是编码器清零、云台机械回零或JY61P角度置零。

输入右轮占空比30（单位%）与左轮比例0.9，板端执行右轮30%、左轮27%。公式为左轮PWM=右轮PWM×比例。线上参数采用整数：right_pwm=300、left_ratio=900；左轮为270。正负仍是既有电气转向，每轮限制±30%。

操作：停车 → 填参数 → 应用参数 → 查看ACK → 启动直行测试。启动按钮也会先SET，收到成功ACK才RUN。运动时SET被拒绝，避免不明确的在线改变。保存参数到电脑只保存到用户目录.motor-control-console.json；重新连接不会自动应用/启动。板端参数暂存在RAM。

开环比例只能补偿当前电量、路面和负载，不能保证所有工况直行。以后底盘速度PID/航向控制需要另行实现。本版“直行测试”仅固定PWM补偿；未实现自主循迹或视觉运行模式。

## 4. 灰度校准

1. 点击停止底盘并确认板端反馈停止。
2. 保持安装高度，让全部8个探头对着黑色，等待至少1秒，点击采集黑色参考。
3. 对着白色，等待至少1秒，点击采集白色参考。
4. 检查采集应答和校准有效标志，观察每通道raw、normalized和黑白判定。
5. normalized黑参考=0、白参考=1000；每个通道黑白原始差值绝对值至少50，否则校准失败。
6. 校准只在RAM保存，断电/复位需重做。跨运行状态的校准请求返回STOP_FIRST，不会悄悄校准。

## 5. 报文与单位

本版借鉴bsp_serial的文本命令思路，但增加序号、严格校验和JSON应答，不是直接兼容原REG/DAT协议。每条命令必须以LF换行结束；CRLF也支持。不能把DMA HT/TC/IDLE回调当完整命令边界。

示例：

```
@1 STATUS
@2 SET right_pwm=300;left_ratio=900
@3 RUN
@4 PING
@5 STOP
@6 CAL BLACK
@7 CAL WHITE
```

SET必须同时包含两个参数，全部检查通过才更新；序号1～2147483647。参数整数千分比，不接收小数、NaN或超限值。回复例如：

```
{"type":"ack","seq":2,"ok":true,"message":"OK"}
```

失败包含STOP_FIRST、INVALID_COMMAND、NOT_READY、GRAY_INVALID_OR_SPAN_SMALL。收到ACK才表示请求已经处理；即使捕获标志已置位，仍应检查calibrated是否有效。运动类请求不自动重发。

遥测每100ms尝试发送一次，type=telemetry、protocol=1。encoder为[右,左]最近10ms计数增量，pwm为[右,左]千分比，imu_mdeg为[roll,pitch,yaw]毫度，gray_raw/gray_norm按CH1～CH8，black_mask中bit0=CH1。10Hz遥测不会完整记录每个100Hz编码器样本。CSV仅导出已收到的遥测。

PC约250ms发PING，板端超过1500ms没有PING/RUN则停止由串口启动的底盘运动。恢复通信只清超时状态，不自动RUN。PC遥测丢失或ACK超时停止心跳并关闭连接，故障后需重新连接与手动启动。CPU暂停或固件死循环时软件超时保护不能执行；这不替代硬件急停。

## 6. 分层

| 层 | 文件 | 职责 |
|---|---|---|
| BSP | bsp_bluetooth_uart.c/.h | UART5循环DMA、FIFO、错误恢复、中断发送 |
| 协议 | component/Remote/remote_protocol.c/.h | 按换行组帧、校验序号/参数、生成请求 |
| 应用 | application/RemoteControl/remote_control.c/.h | 命令执行、左右轮比例、校准、遥测与心跳 |
| 现有模块 | bsp_wheel、grayscale、jy61p | 控制和采集的既有实现 |
| PC | tools/bluetooth_console/app.py | 串口线程、应答、曲线、表格、日志、CSV |

HAL回调仍只有一份，在bsp_uart_callbacks按串口分发。UART5 Cube配置已有DMA1 Stream0 Channel4循环RX与UART5全局中断；本次补上真正启动ReceiveToIdle_DMA和应用读取，不需要重新选引脚。发送采用中断加持久缓冲区，优先发送命令应答，避免大段阻塞打印影响主循环。

## 7. CubeMonitor写变量速查

CubeMX是生成外设配置的工具，不负责运行时写变量。CubeMonitor中：inject → variables → write panel → acquisition out；variables导入当前ELF里的module_test.command并选Unsigned32，部署后点击inject一次，在Dashboard填2并WRITE可请求停轮。主循环执行后command回到0正常；last_result=0表示该测试命令成功。不要与蓝牙RUN或CLion调试同时控制轮子。

## 8. 验证范围

编译及主机自动测试可验证参数处理、分包、校准流程、心跳停轮、数据解析和UI逻辑。未烧录，未连接真实蓝牙COM，未实测左右轮直行或JY61P输出；这些须完成现场验收。演示启动参数--demo只生成标注的模拟数据，不连接硬件。
