# 蓝牙无数据：USART2空闲中断风暴

2026-12-06，用户确认主控及蓝牙已供电，COM12仍连续收到0字节。

## 实测依据

只读采样bluetooth_no_data_live.json：CPU running，SystemCoreClock=168000000；三次uwTick均0x4d181（315777ms）。ICSR活动异常号54，即USART2。没有置位CFSR/HFSR。

短暂停核取得调用栈后已resume，见uart2_stuck.txt。主循环停在灰度采样处，被USART2中断持续抢占。USART2寄存器：SR=0x1FE，CR1=0x201C（IDLEIE仍开启），CR3=0；huart2.ReceptionType=STANDARD，RxState=READY。HAL旧逻辑仅在TOIDLE模式处理IDLE，因此该组合不断触发而不清除IDLE。

该路error_count=48057，framing_errors=31561，noise_errors=37797，restart_count=47934，restart_pending=1。蓝牙也有一次接收溢出及FIFO溢出，主循环无法执行恢复任务。大量线路错误的初始原因尚未确定，不据此认定某台电机损坏。

## 软件缺陷

HAL_UARTEx_ReceiveToIdle_DMA先检查ReceptionType，再清IDLE并开IDLEIE。错误中断若发生在检查后，会把接收改回STANDARD；函数返回后仍继续开启IDLEIE，造成实测的孤立中断源。错误回调将恢复留给主循环，而中断风暴使主循环无法运行。

## 修改

1. 仅将DMA启动之后的状态检查和IDLE开启放入短临界区，保存并恢复原PRIMASK，不把DMA启动/等待放进临界区。同时检查DMA启动返回值。
2. HAL_UART_IRQHandler对非TOIDLE模式残留的IDLEIE清理，继续处理其余中断，避免孤立IDLE源拖死系统。

本补丁位于Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_uart.c，后续替换HAL库时需要保留或重新验证等效修复。

## 验证和边界

tests/modules_host/test_uart_idle_race.py提取实际HAL函数并编译，在检查/开IDLE之间注入错误。旧代码断言失败；新代码通过，还覆盖普通启动、提前错误、DMA启动失败、原关中断状态及无效/忙输入。无线串口与云台主机回归通过，Debug ELF已编译。

未烧录、未复位、未写目标RAM或发送运动指令；只改源码并编译。ST-Link已释放。新版需用户烧录；未进行实物故障注入，不能声称所有蓝牙丢帧均已解决。旧源码和ELF备份：backups/before_uart_idle_storm_20261206。
