<#
.SYNOPSIS
    ESP32-S3 量产 Secure Boot V2 与 Flash Encryption 烧录脚本（默认 Dry-Run，防误烧 eFuse）。

.DESCRIPTION
    警告：烧录 eFuse 属于不可逆硬件操作！开发调试板上严禁使用 -ConfirmBurnEfuse。
    本脚本默认仅检查构建产物与打印将要执行的命令；仅当量产工位显式传入
    -ConfirmBurnEfuse -Port <COMx> -SecureBootKey <pem> 时才会烧写硬件 eFuse。
#>
[CmdletBinding()]
param(
    [string]$ProjectDir = "d:\QLDownload\showlcd\touch_led_esp32_ats",
    [string]$Port = "",
    [string]$SecureBootKey = "",
    [switch]$EnableFlashEncryption,
    [switch]$ConfirmBurnEfuse
)

$ErrorActionPreference = "Stop"

$AppSigned = Join-Path $ProjectDir "build\grating_ats_console_signed.bin"
$Bootloader = Join-Path $ProjectDir "build\bootloader\bootloader.bin"
$PartTable = Join-Path $ProjectDir "build\partition_table\partition-table.bin"
$OtaData = Join-Path $ProjectDir "build\ota_data_initial.bin"

Write-Host "=== ESP32-S3 量产安全启动检查 ==="
foreach ($f in @($Bootloader, $PartTable, $OtaData, $AppSigned)) {
    if (-not (Test-Path $f)) {
        Write-Warning "缺少产物: $f"
    } else {
        Write-Host "  OK: $f ($((Get-Item $f).Length) B)"
    }
}

Write-Host ""
Write-Host "建议的量产 sdkconfig 安全项："
Write-Host "  CONFIG_SECURE_BOOT=y"
Write-Host "  CONFIG_SECURE_BOOT_V2_ENABLED=y"
Write-Host "  CONFIG_SECURE_BOOT_V2_RSA_ENABLED=y"
if ($EnableFlashEncryption) {
    Write-Host "  CONFIG_SECURE_FLASH_ENC_ENABLED=y"
    Write-Host "  CONFIG_SECURE_FLASH_ENCRYPTION_MODE_RELEASE=y"
}

if (-not $ConfirmBurnEfuse) {
    Write-Host ""
    Write-Host "[DRY-RUN] 未传入 -ConfirmBurnEfuse，未执行任何 eFuse 写入或串口操作。"
    Write-Host "量产烧录时请显式传入：-Port <COMx> -SecureBootKey <sb_key.pem> -ConfirmBurnEfuse"
    exit 0
}

if ([string]::IsNullOrWhiteSpace($Port)) {
    throw "量产烧录必须指定 -Port <COMx>。"
}
if ([string]::IsNullOrWhiteSpace($SecureBootKey) -or -not (Test-Path $SecureBootKey)) {
    throw "请通过 -SecureBootKey 指定量产 Secure Boot V2 RSA-3072 签名文件。"
}

Write-Warning "即将向 $Port 上的 ESP32-S3 写入不可逆 eFuse（Secure Boot V2）！5 秒后继续，Ctrl+C 可取消..."
Start-Sleep -Seconds 5

$IdfPy = "idf.py"
Write-Host "[1/2] 计算并烧写 Secure Boot V2 公钥摘要至 eFuse..."
& espsecure.py digest_sbv2_public_key --keyfile $SecureBootKey --output ".\sbv2_digest.bin"
if ($LASTEXITCODE -ne 0) { throw "公钥摘要计算失败！" }

& espefuse.py --port $Port burn_key BLOCK_KEY0 ".\sbv2_digest.bin" SECURE_BOOT_DIGEST0
if ($LASTEXITCODE -ne 0) { throw "burn_key 失败！" }

& espefuse.py --port $Port burn_efuse SECURE_BOOT_EN 1
if ($LASTEXITCODE -ne 0) { throw "burn_efuse SECURE_BOOT_EN 失败！" }

Write-Host "[2/2] 烧录已启用安全启动的引导程序与分区表（请确认已在 sdkconfig 开启对应开关后重新 idf.py build）..."
& $IdfPy -C $ProjectDir -p $Port flash
if ($LASTEXITCODE -ne 0) { throw "idf.py flash 失败！" }

Write-Host "DONE: ESP32-S3 量产安全启动烧录完成。"
