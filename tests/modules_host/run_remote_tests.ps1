$ErrorActionPreference = 'Stop'
$projectRoot = (Resolve-Path (Join-Path $PSScriptRoot '../..')).Path
$compiler = 'C:/Program Files/JetBrains/CLion 2026.2.2/bin/mingw/bin/gcc.exe'
Push-Location $projectRoot
try {
    New-Item -ItemType Directory -Force build/host-tests | Out-Null
    & $compiler -std=c11 -Wall -Wextra -Werror -Itests/modules_host -Ibsp/Inc -Icomponent/Motor -Icomponent/Grayscale -Icomponent/IMU -Icomponent/Remote -Iapplication/Gimbal -Icomponent/controller -Iapplication/ModuleTest -Iapplication/RemoteControl -Iapplication/Chassis -Iapplication/LineTrack -Icomponent/controller tests/modules_host/test_remote.c bsp/Src/bsp_wheel.c bsp/Src/bsp_grayscale.c bsp/Src/bsp_sensor_uart.c bsp/Src/bsp_motor_uart.c component/Motor/wheel_encoder.c component/Motor/EMM_motor.c component/Grayscale/grayscale.c component/IMU/jy61p.c application/ModuleTest/module_test.c application/Gimbal/gimbal_control.c component/Remote/remote_protocol.c application/RemoteControl/remote_control.c application/Chassis/chassis_control.c application/LineTrack/line_track.c component/controller/PID.c component/controller/quintic.c -lm -o build/host-tests/remote.exe
    if ($LASTEXITCODE -ne 0) { throw '无线串口集成测试编译失败' }
    & $compiler -std=c11 -Wall -Wextra -Werror -Itests/modules_host -Ibsp/Inc tests/modules_host/test_bluetooth_dma.c bsp/Src/bsp_bluetooth_uart.c -o build/host-tests/bluetooth_dma.exe
    if ($LASTEXITCODE -ne 0) { throw 'Bluetooth DMA test compile failed' }
    & ./build/host-tests/bluetooth_dma.exe
    if ($LASTEXITCODE -ne 0) { throw 'Bluetooth DMA test failed' }
    & ./build/host-tests/remote.exe
    if ($LASTEXITCODE -ne 0) { throw '无线串口集成测试失败' }
} finally { Pop-Location }


