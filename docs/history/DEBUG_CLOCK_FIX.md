# CLion 调试启动进入 Error_Handler 的原因

2026-11-16，现场调用栈：Error_Handler(main.c:180) ← SystemClock_Config(main.c:149) ← main(main.c:86)。触发位置是 HAL_RCC_OscConfig 返回非 HAL_OK。

通过正在运行的 OpenOCD 的本地 telnet 端口只读取得 RCC：CR=0x03036F83，PLLCFGR=0x08012008，CFGR=0x0000100A。HSE 已就绪，系统时钟选用了 PLL；PLL 参数正是本机 target/stm32f4x.cfg 的 reset-init 事件配置：HSI/8*128/4=64MHz。

CLion 当前以 reset init 启动；本工程 SystemInit 不恢复 RCC 默认状态。应用随后请求 HSE、M=8、N=336、P=2、Q=7。HAL_RCC_OscConfig 检查到当前系统正在使用参数不同的 PLL，返回 HAL_ERROR。因此这是调试器预配置时钟与应用时钟初始化冲突，并非暂停动作把正常程序跳转到错误函数。

修复：在项目 stm32f407_stlink.cfg 加载 target/stm32f4x.cfg 后，覆盖 reset-init 事件，仅设置 adapter speed 1000，不再预先启用64MHz PLL。保留芯片复位时钟状态，由应用配置168MHz。烧录及调试共用这份项目CFG；未修改OpenOCD安装目录。

使用：结束当前Debug会话，再启动Debug，让OpenOCD加载新CFG。若停在main入口，恢复执行。旧会话已经困在Error_Handler，单纯Resume无法恢复。修复不需要修改或重新生成ELF；新会话可能按原有ALWAYS设置重新烧录。

本次确认了故障现场与配置原因；修改后尚需重启调试会话验证主循环、采样和电机运行。
