$buildFolder = Join-Path $PSScriptRoot "..\build\Debug"
$outputFile = Join-Path $PSScriptRoot "flash-generated.jlink"

$elf = Get-ChildItem -Path $buildFolder -Filter "*.elf" -File |
    Select-Object -First 1

if ($null -eq $elf)
{
    throw "找不到 ELF 檔案：$buildFolder"
}

$commands = @(
    "device STM32H723VG"
    "si SWD"
    "speed 4000"
    "r"
    "h"
    "loadfile `"$($elf.FullName)`""
    "r"
    "g"
    "exit"
)

$commands | Set-Content -Path $outputFile -Encoding ASCII

Write-Host "已找到 ELF：$($elf.FullName)"
Write-Host "已產生 J-Link 指令檔：$outputFile"