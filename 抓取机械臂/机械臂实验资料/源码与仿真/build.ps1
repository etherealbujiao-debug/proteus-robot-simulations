param([Parameter(Mandatory=$true)][string]$ToolBin,[string]$PackRoot="$env:LOCALAPPDATA\Arm\Packs")
$ErrorActionPreference='Stop'
Push-Location $PSScriptRoot
try {
    & "$ToolBin\armasm.exe" --cpu Cortex-M3 startup_stm32f10x_md.s -o Objects/startup.o
    if ($LASTEXITCODE) { throw 'startup assembly failed' }
    & "$ToolBin\armclang.exe" --target=arm-arm-none-eabi -mcpu=cortex-m3 -mthumb -O0 -DSTM32F10X_MD "-I$PackRoot\ARM\CMSIS\6.1.0\CMSIS\Core\Include" "-I$PackRoot\Keil\STM32F1xx_DFP\2.4.1\Device\Include" -c robot_arm_180.c -o Objects/arm.o
    if ($LASTEXITCODE) { throw 'compile failed' }
    & "$ToolBin\armlink.exe" Objects/arm.o Objects/startup.o --scatter robot.sct --cpu Cortex-M3 --entry Reset_Handler -o Objects/arm.axf
    if ($LASTEXITCODE) { throw 'link failed' }
    & "$ToolBin\fromelf.exe" --i32combined --output Objects/arm_0180.hex Objects/arm.axf
    if ($LASTEXITCODE) { throw 'HEX export failed' }
} finally { Pop-Location }
