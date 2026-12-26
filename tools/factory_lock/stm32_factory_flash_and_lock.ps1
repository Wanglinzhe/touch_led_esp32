<#
.SYNOPSIS
    STM32G431 量产烧录与硬件锁脚本（BL v0x03 + 已签名主程序 + 可选 WRP / RDP1）。
    默认仅执行校验与烧录，不会启用 RDP 读保护；绝对禁止启用 RDP Level 2（永久锁死）。

.EXAMPLE
    .\stm32_factory_flash_and_lock.ps1 -AppSigned ..\..\lower_board\stm32g431\mdk\Objects\grating_lower_g431_signed.bin -FwVer 0x30
    .\stm32_factory_flash_and_lock.ps1 -AppSigned <signed.bin> -FwVer 0x30 -EnableWrp -EnableRdp1
#>
[CmdletBinding()]
param(
    [Parameter(Mandatory = $true)]
    [string]$AppSigned,

    [string]$BootloaderBin = "..\..\lower_board\stm32g431\bootloader\Objects\stm32_usb_bootloader.bin",
    [string]$FwVer = "0x30",
    [string]$OutCombined = ".\factory_stm32_full_128k.bin",
    [string]$Python = "",
    [switch]$SkipFlash,
    [switch]$EnableWrp,
    [switch]$EnableRdp1
)

$ErrorActionPreference = "Stop"
$ScriptDir = Split-Path -Parent $MyInvocation.MyCommand.Path
$ToolsDir = Split-Path -Parent $ScriptDir
if ([string]::IsNullOrWhiteSpace($Python)) {
    $Py312 = Join-Path $env:LOCALAPPDATA "Programs\Python\Python312\python.exe"
    if (Test-Path $Py312) { $Python = $Py312 } else { $Python = "python" }
}

Write-Host "[1/4] 校验已签名主程序镜像 (ECDSA-P256 KSSG)..."
& $Python (Join-Path $ToolsDir "ks_sec_tool.py") verify-bin --in $AppSigned --target 1
if ($LASTEXITCODE -ne 0) {
    throw "主程序签名校验失败，已中止量产烧录！"
}

Write-Host "[2/4] 合并 Bootloader v0x03 + 已签名主程序 + Metadata (128 KB)..."
$BlFull = Resolve-Path $BootloaderBin
if ((Get-Item $BlFull).Length -gt 16384) {
    throw "Bootloader 超过 16 KB 上限！"
}
& $Python (Join-Path $ToolsDir "ks_updater.py") combine --bl $BlFull --app (Resolve-Path $AppSigned) --fw-ver $FwVer --out $OutCombined
if ($LASTEXITCODE -ne 0) {
    throw "镜像合并失败！"
}

if ($SkipFlash) {
    Write-Host "[SKIP] 已生成量产合并镜像: $OutCombined (未执行 SWD 烧录与锁片)"
    exit 0
}

$StmCli = Get-Command "STM32_Programmer_CLI" -ErrorAction SilentlyContinue
if (-not $StmCli) {
    $StmCliPath = "C:\Program Files\STMicroelectronics\STM32Cube\STM32CubeProgrammer\bin\STM32_Programmer_CLI.exe"
    if (Test-Path $StmCliPath) { $StmCli = $StmCliPath }
} else {
    $StmCli = $StmCli.Source
}
if (-not $StmCli) {
    throw "未找到 STM32_Programmer_CLI，请安装 STM32CubeProgrammer 后重试（合并镜像已生成于 $OutCombined）。"
}

Write-Host "[3/4] 通过 SWD 烧录 128 KB 完整镜像到 0x08000000..."
& $StmCli -c port=SWD mode=UR -w (Resolve-Path $OutCombined) 0x08000000 -v -rst
if ($LASTEXITCODE -ne 0) {
    throw "SWD 烧录失败！"
}

Write-Host "[4/4] 选项字节安全配置..."
if ($EnableWrp) {
    # 保护 Bootloader 页 0..7 (0x08000000 - 0x08003FFF) 防止被写擦
    Write-Host "  -> 启用 WRP1A 写保护（Page 0..7）"
    & $StmCli -c port=SWD mode=UR -ob WRP1A_STRT=0x00 WRP1A_END=0x07
    if ($LASTEXITCODE -ne 0) { throw "WRP1A 配置失败！" }
} else {
    Write-Host "  -> 跳过 WRP1A（如需锁定 Bootloader 区请加 -EnableWrp）"
}

if ($EnableRdp1) {
    Write-Warning "即将启用 RDP Level 1 (0xBB)：SWD 读取 Flash 将被硬件禁止（如需恢复可降回 0xAA，会触发整片擦除）。"
    & $StmCli -c port=SWD mode=UR -ob RDP=0xBB
    if ($LASTEXITCODE -ne 0) { throw "RDP Level 1 配置失败！" }
} else {
    Write-Host "  -> 跳过 RDP（如需量产防读出请显式添加 -EnableRdp1；严禁设置 RDP=0xCC）"
}

Write-Host "DONE: STM32G431 量产烧录流程完成。"
