<#
.SYNOPSIS
    STM32G431 量产烧录、一机一密授权签发与硬件锁脚本（BL v0x04 + 签名主程序 + 可选 WRP / RDP1）。
    默认仅执行校验与烧录，不会启用 RDP 读保护；绝对禁止启用 RDP Level 2（永久锁死）。

.EXAMPLE
    .\stm32_factory_flash_and_lock.ps1 -AppSigned ..\..\lower_board\stm32g431\mdk\Objects\grating_lower_g431_signed.bin -FwVer 0x31
    .\stm32_factory_flash_and_lock.ps1 -AppSigned <signed.bin> -FwVer 0x31 -Port COM22 -IssueLicense -ProvisionI2c -EnableWrp -EnableRdp1
#>
[CmdletBinding()]
param(
    [Parameter(Mandatory = $true)]
    [string]$AppSigned,

    [string]$BootloaderBin = "..\..\lower_board\stm32g431\bootloader\Objects\stm32_usb_bootloader.bin",
    [string]$FwVer = "0x31",
    [string]$OutCombined = ".\factory_stm32_full_128k.bin",
    [string]$Port = "",
    [string]$LicenseOutDir = ".\licenses",
    [string]$Python = "",
    [switch]$SkipFlash,
    [switch]$IssueLicense,
    [switch]$ProvisionI2c,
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

Write-Host "[1/5] 校验已签名主程序镜像 (ECDSA-P256 KSSG v2)..."
& $Python (Join-Path $ToolsDir "ks_sec_tool.py") verify-bin --in $AppSigned --target 1
if ($LASTEXITCODE -ne 0) {
    throw "主程序签名校验失败，已中止量产烧录！"
}

Write-Host "[2/5] 合并 Bootloader v0x04 + 已签名主程序 + Metadata (128 KB)..."
$BlFull = Resolve-Path $BootloaderBin
if ((Get-Item $BlFull).Length -gt 16384) {
    throw "Bootloader 超过 16 KB 上限！"
}
& $Python (Join-Path $ToolsDir "ks_updater.py") combine --bl $BlFull --app (Resolve-Path $AppSigned) --fw-ver $FwVer --out $OutCombined
if ($LASTEXITCODE -ne 0) {
    throw "镜像合并失败！"
}

if ($SkipFlash) {
    Write-Host "[SKIP] 已生成量产合并镜像: $OutCombined (未执行 SWD 烧录、授权签发与锁片)"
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

Write-Host "[3/5] 通过 SWD 烧录 128 KB 完整镜像到 0x08000000..."
& $StmCli -c port=SWD mode=UR -w (Resolve-Path $OutCombined) 0x08000000 -v -rst
if ($LASTEXITCODE -ne 0) {
    throw "SWD 烧录失败！"
}

if ($IssueLicense -or $ProvisionI2c) {
    if ([string]::IsNullOrWhiteSpace($Port)) {
        throw "执行 -IssueLicense 或 -ProvisionI2c 必须指定 -Port <COMx>。"
    }
    Write-Host "[4/5] 通过 ECDH 握手读取芯片 96-bit UID 并签发单机 .kslic 授权..."
    Start-Sleep -Milliseconds 1200
    $info = & $Python (Join-Path $ToolsDir "ks_updater.py") info --port $Port
    Write-Host "  $info"
    if ($info -match 'UID=([0-9A-F]{24})') {
        $uid = $Matches[1]
    } else {
        throw "无法读取目标设备 UID！"
    }
    New-Item -ItemType Directory -Force -Path $LicenseOutDir | Out-Null
    $licPath = Join-Path $LicenseOutDir "$uid.kslic"
    & $Python (Join-Path $ToolsDir "ks_sec_tool.py") issue-license --uid $uid --perms 0x0F --out $licPath
    if ($LASTEXITCODE -ne 0) { throw "签发单机授权失败！" }

    if ($ProvisionI2c) {
        Write-Host "  -> 写入本机唯一随机 I2C 配对密钥 (ESP32 NVS + STM32 Page 62)..."
        & $Python (Join-Path $ToolsDir "ks_updater.py") provision-i2c --port $Port --lic $licPath
        if ($LASTEXITCODE -ne 0) { throw "I2C 一机一密配对失败！" }
    }
} else {
    Write-Host "[4/5] 跳过授权签发与 I2C 配对（如需执行请加 -Port <COMx> -IssueLicense -ProvisionI2c）"
}

Write-Host "[5/5] 选项字节安全配置..."
if ($EnableWrp) {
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
