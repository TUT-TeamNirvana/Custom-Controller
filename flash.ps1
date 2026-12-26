# Flash GM3510_CustomCtrl firmware to RoboMaster C-Board (STM32F407IGHx) via OpenOCD
# Usage:
#   .\flash.ps1                     # Debug + CMSIS-DAP (default)
#   .\flash.ps1 -Probe jlink        # Debug + J-Link
#   .\flash.ps1 -Preset Release     # Release + CMSIS-DAP
param(
    [ValidateSet('Debug', 'Release')]
    [string]$Preset = 'Debug',

    [ValidateSet('dap', 'jlink')]
    [string]$Probe = 'dap'
)

$ErrorActionPreference = 'Stop'
$root = Split-Path -Parent $MyInvocation.MyCommand.Path
Push-Location $root
try {
    if (-not (Get-Command openocd -ErrorAction SilentlyContinue)) {
        throw 'Missing openocd in PATH.'
    }

    $candidates = @(
        (Join-Path $root ("build\$Preset\GM3510_CustomCtrl.elf")),
        (Join-Path $root ("cmake-build-" + $Preset.ToLower() + "\GM3510_CustomCtrl.elf"))
    ) | Where-Object { Test-Path -LiteralPath $_ }

    if ($candidates.Count -eq 0) {
        throw "Missing GM3510_CustomCtrl.elf in build\$Preset or cmake-build-$($Preset.ToLower()), build the project first."
    }
    $elf = ($candidates | Get-Item | Sort-Object LastWriteTime -Descending | Select-Object -First 1).FullName

    $cfg = if ($Probe -eq 'jlink') { 'openocd_jlink.cfg' } else { 'stm32f407.cfg' }
    $elfTcl = $elf.Replace('\', '/')

    Write-Host ("OpenOCD Flash: [{0}] C-Board STM32F407IGHx ({1}), Probe: {2}" -f $Preset, $elf, $Probe) -ForegroundColor Cyan
    & openocd -f $cfg -c "program {$elfTcl} verify reset exit"
    if ($LASTEXITCODE -ne 0) { throw 'OpenOCD flash failed' }

    Write-Host ''
    Write-Host 'Flash OK, target reset and running.' -ForegroundColor Green
    Write-Host 'Log view: J-Link RTT Viewer (STM32F407IG, SWD, Auto Detection) or .\rtt.ps1'
}
finally {
    Pop-Location
}
