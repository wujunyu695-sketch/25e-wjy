$ErrorActionPreference = 'Stop'
$projectRoot = (Resolve-Path (Join-Path $PSScriptRoot '../..')).Path
$compiler = 'C:/Program Files/JetBrains/CLion 2026.2.2/bin/mingw/bin/gcc.exe'
Push-Location $projectRoot
try {
    New-Item -ItemType Directory -Force build/host-tests | Out-Null
    & $compiler -std=c11 -Wall -Wextra -Werror -Itests/modules_host -Ibsp/Inc -Icomponent/Motor -Icomponent/Grayscale -Icomponent/IMU -Iapplication/Gimbal -Icomponent/controller -Iapplication/ModuleTest tests/modules_host/test_modules.c bsp/Src/bsp_wheel.c bsp/Src/bsp_grayscale.c bsp/Src/bsp_sensor_uart.c bsp/Src/bsp_motor_uart.c component/Motor/wheel_encoder.c component/Motor/EMM_motor.c component/Grayscale/grayscale.c component/IMU/jy61p.c application/ModuleTest/module_test.c application/Gimbal/gimbal_control.c component/controller/PID.c -lm -o build/host-tests/modules.exe
    if ($LASTEXITCODE -ne 0) { throw '模块测试编译失败' }
    & ./build/host-tests/modules.exe
    if ($LASTEXITCODE -ne 0) { throw '模块测试失败' }
    foreach ($scenario in 0..0) {
        & ./build/host-tests/modules.exe $scenario
        if ($LASTEXITCODE -ne 0) { throw "上电运行场景 $scenario 测试失败" }
    }
    & $compiler -std=c11 -Wall -Wextra -Werror -Itests/vision_host -Icomponent/Motor -Icomponent/controller -Iapplication/Gimbal tests/vision_host/test_vision.c component/Motor/EMM_motor.c component/controller/PID.c application/Gimbal/vision_control.c -lm -o build/host-tests/vision.exe
    if ($LASTEXITCODE -ne 0) { throw '原步进/视觉测试编译失败' }
    & ./build/host-tests/vision.exe
    if ($LASTEXITCODE -ne 0) { throw '原步进/视觉回归测试失败' }
} finally { Pop-Location }
