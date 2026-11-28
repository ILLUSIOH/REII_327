param(
    [string]$CubeF4 = "$env:USERPROFILE\STM32Cube\Repository\STM32Cube_FW_F4_V1.28.3",
    [string]$Gcc,
    [string]$BuildDirectory = (Join-Path $PSScriptRoot 'build')
)

$ErrorActionPreference = 'Stop'

if (-not $Gcc) {
    $idePlugins = Join-Path $env:USERPROFILE 'STM32CubeIDE_2.2.0\STM32CubeIDE\plugins'
    $compilerPattern = Join-Path $idePlugins 'com.st.stm32cube.ide.mcu.externaltools.gnu-tools-for-stm32.*\tools\bin\arm-none-eabi-gcc.exe'
    $Gcc = Get-Item -Path $compilerPattern -ErrorAction SilentlyContinue |
        Select-Object -First 1 -ExpandProperty FullName
    if (-not $Gcc) {
        $Gcc = (Get-Command arm-none-eabi-gcc.exe -ErrorAction Stop).Source
    }
}

$hal = Join-Path $CubeF4 'Drivers/STM32F4xx_HAL_Driver'
$cmsis = Join-Path $CubeF4 'Drivers/CMSIS'
$device = Join-Path $cmsis 'Device/ST/STM32F4xx'
$template = Join-Path $CubeF4 'Projects/STM32F411RE-Nucleo/Templates'
$linker = Join-Path $template 'STM32CubeIDE/STM32F411RETX_FLASH.ld'
$common = Join-Path (Split-Path -Parent $PSScriptRoot) 'common'
$elf = Join-Path $BuildDirectory 'reii_rf_sender.elf'

if (-not (Test-Path -LiteralPath $linker -PathType Leaf)) {
    throw "STM32CubeF4 template not found at $template. Pass the STM32CubeF4 installation root with -CubeF4."
}

$flags = @(
    '-mcpu=cortex-m4', '-mthumb', '-mfpu=fpv4-sp-d16', '-mfloat-abi=hard',
    '-std=c11', '-Os', '-g', '-ffunction-sections', '-fdata-sections',
    '-DSTM32F411xE', '-DUSE_HAL_DRIVER',
    "-I$common", "-I$hal/Inc", "-I$cmsis/Include", "-I$device/Include", "-I$template/Inc"
)
$sources = @(
    "$PSScriptRoot/main.c", "$PSScriptRoot/reii_rf_stm32.c", "$common/reii_rf.c",
    "$device/Source/Templates/gcc/startup_stm32f411xe.s",
    "$device/Source/Templates/system_stm32f4xx.c",
    "$hal/Src/stm32f4xx_hal.c",
    "$hal/Src/stm32f4xx_hal_cortex.c",
    "$hal/Src/stm32f4xx_hal_dma.c",
    "$hal/Src/stm32f4xx_hal_gpio.c",
    "$hal/Src/stm32f4xx_hal_rcc.c",
    "$hal/Src/stm32f4xx_hal_spi.c",
    "$hal/Src/stm32f4xx_hal_uart.c"
)

New-Item -ItemType Directory -Path $BuildDirectory -Force | Out-Null
& $Gcc @flags @sources --specs=nano.specs --specs=nosys.specs "-T$linker" '-Wl,--gc-sections' -o $elf
if ($LASTEXITCODE -ne 0) {
    throw "STM32F411 build failed with GCC exit code $LASTEXITCODE."
}
Write-Output $elf
