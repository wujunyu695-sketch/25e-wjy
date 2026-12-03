# 发布检查记录 · 2026-12-03

- 从当前 STM32 工程复制源码、CubeMX 配置、HAL/CMSIS、测试和蓝牙软件源码，保留第三方许可文件。
- 新增 README 接线、构建、控制流程、蓝牙调参及协议说明；历史说明集中到 docs/history。
- 修正 CMake 中 application/Motor 为实际目录 application/motor，避免大小写敏感系统找不到文件；未修改控制算法。
- 在独立发布目录重新配置并编译 Debug 固件通过。GNU Arm GCC 14.3.1；FLASH 73684 B / 512 KB，RAM 10568 B / 128 KB。
- run_tests.ps1、run_remote_tests.ps1 通过：模块、编码器、DMA、IMU、云台、遥控、底盘、循迹与原视觉模拟回归。
- C 测试生成遥测样本后，Python test_console + test_gimbal 共 22 项通过；test_ui 另 1 项通过。首次在样本生成前启动的 Python 测试报错并被中止，随后按正确依赖顺序重跑通过。
- 使用本次复制源码重新执行 PyInstaller，Windows MotorConsole 目录打包成功；发布 ZIP 包含 EXE 和 _internal。
- 检查常见 GitHub/OpenAI token 和私钥标记，未发现匹配；缓存、环境、历史二进制与日志由 .gitignore 排除。
- 本次没有烧录、连接真实蓝牙或驱动实体电机，也没有完成 EXE 实机验收。

源码仓库之外另备有 MotorConsole-windows-20261203.zip 和 motor-control.elf，供 GitHub Release 使用。远端发布状态以实际仓库/Release 为准。
