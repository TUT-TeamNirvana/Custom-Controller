# View GM3510_CustomCtrl RTT Channel 0 log via OpenOCD RTT Server (for DAP-Link or J-Link)
# Usage:
#   .\rtt.ps1                       # Debug + CMSIS-DAP (default)
#   .\rtt.ps1 -Probe jlink          # Debug + J-Link
[CmdletBinding()]
param(
    [ValidateSet('Debug', 'Release')]
    [string]$Preset = 'Debug',

    [ValidateSet('dap', 'jlink')]
    [string]$Probe = 'dap',

    [int]$Port = 9090,

    [int]$Speed = 4000
)

$ErrorActionPreference = 'Stop'
$root = Split-Path -Parent $MyInvocation.MyCommand.Path
Push-Location $root

$proc = $null
$client = $null
$stream = $null
$interactive = $false
$oldCtrlC = $false
$oldEncoding = $null

try {
    foreach ($tool in 'openocd', 'arm-none-eabi-nm') {
        if (-not (Get-Command $tool -ErrorAction SilentlyContinue)) {
            throw "Missing $tool in PATH."
        }
    }

    $candidates = @(
        (Join-Path $root ("build\$Preset\GM3510_CustomCtrl.elf")),
        (Join-Path $root ("cmake-build-" + $Preset.ToLower() + "\GM3510_CustomCtrl.elf"))
    ) | Where-Object { Test-Path -LiteralPath $_ }

    if ($candidates.Count -eq 0) {
        throw "Missing GM3510_CustomCtrl.elf in build\$Preset or cmake-build-$($Preset.ToLower()), build the project first."
    }
    $elf = ($candidates | Get-Item | Sort-Object LastWriteTime -Descending | Select-Object -First 1).FullName

    $addr = $null
    $scanSize = '0x400'
    $nmLine = (& arm-none-eabi-nm $elf) | Where-Object { $_ -match '\s_SEGGER_RTT$' } | Select-Object -First 1
    if ($null -ne $nmLine -and $nmLine -match '^\s*([0-9a-fA-F]+)\s') {
        $addr = '0x' + $Matches[1]
        Write-Host "RTT control block: $addr (_SEGGER_RTT)" -ForegroundColor DarkGray
    }
    else {
        $addr = '0x20000000'
        $scanSize = '0x4000'
        Write-Host 'Warning: _SEGGER_RTT symbol not found, scanning 0x20000000..0x20004000' -ForegroundColor Yellow
    }

    $cfg = if ($Probe -eq 'jlink') { 'openocd_jlink.cfg' } else { 'stm32f407.cfg' }
    if (-not (Test-Path -LiteralPath (Join-Path $root $cfg))) {
        throw "Missing $cfg"
    }

    $openocdArgs = @(
        ('-f "{0}"' -f $cfg),
        ('-c "adapter speed {0}"' -f $Speed),
        '-c "init"',
        ('-c "rtt setup {0} {1}"' -f $addr, $scanSize),
        '-c "rtt start"',
        ('-c "rtt server start {0} 0"' -f $Port)
    ) -join ' '

    Write-Host "Starting OpenOCD RTT Server ($Preset / C-Board, $cfg, $Speed kHz)..." -ForegroundColor DarkGray
    $psi = New-Object System.Diagnostics.ProcessStartInfo
    $psi.FileName = (Get-Command openocd).Source
    $psi.Arguments = $openocdArgs
    $psi.WorkingDirectory = $root
    $psi.UseShellExecute = $false
    $psi.RedirectStandardOutput = $true
    $psi.RedirectStandardError = $true
    $psi.CreateNoWindow = $true

    $proc = New-Object System.Diagnostics.Process
    $proc.StartInfo = $psi
    [void]$proc.Start()
    $outTask = $proc.StandardOutput.ReadToEndAsync()
    $errTask = $proc.StandardError.ReadToEndAsync()

    $deadline = (Get-Date).AddSeconds(20)
    while ((Get-Date) -lt $deadline) {
        if ($proc.HasExited) { break }
        try {
            $client = New-Object System.Net.Sockets.TcpClient
            $client.Connect('127.0.0.1', $Port)
            break
        }
        catch {
            if ($null -ne $client) { $client.Close(); $client = $null }
            Start-Sleep -Milliseconds 200
        }
    }

    if ($null -eq $client) {
        if (-not $proc.HasExited) {
            try { $proc.Kill() } catch { }
            $proc.WaitForExit(3000) | Out-Null
        }
        $details = ''
        try { $details += $errTask.Result } catch { }
        try { $details += $outTask.Result } catch { }
        throw ("RTT server failed to start on port $Port.`nOpenOCD output:`n$details")
    }

    $oldEncoding = [Console]::OutputEncoding
    [Console]::OutputEncoding = [System.Text.Encoding]::UTF8

    $stream = $client.GetStream()
    $enc = [System.Text.Encoding]::UTF8
    $decoder = $enc.GetDecoder()
    $charBuf = New-Object char[] 4096
    $ansi = [regex]'\x1B\[[0-9;?]*[A-Za-z]'
    $buf = New-Object byte[] 4096

    $interactive = -not [Console]::IsInputRedirected
    if ($interactive) {
        $oldCtrlC = [Console]::TreatControlCAsInput
        [Console]::TreatControlCAsInput = $true
    }

    Write-Host ''
    Write-Host "=== RTT Terminal 0 (C-Board [$Preset] CAN1 GM3510 3-Axis CustomCtrl) ===" -ForegroundColor Cyan
    Write-Host 'Keys: [d] enable/stop  [z] zero  [0/1/2/3] axis  [+/-] torque  [x/space] STOP  [h] help  Ctrl+C quit' -ForegroundColor Cyan
    Write-Host ''

    while (-not $proc.HasExited) {
        $gotData = $false

        while ($stream.DataAvailable) {
            $n = $stream.Read($buf, 0, $buf.Length)
            if ($n -le 0) { break }
            $charCount = $decoder.GetChars($buf, 0, $n, $charBuf, 0)
            $text = [string]::new($charBuf, 0, $charCount)
            [Console]::Write($ansi.Replace($text, ''))
            $gotData = $true
        }

        if ($interactive -and [Console]::KeyAvailable) {
            $key = [Console]::ReadKey($true)
            $ch = $key.KeyChar
            if ($ch -eq [char]3) { break }
            if ([char]::IsControl($ch) -and $ch -ne "`r") { continue }

            $bytes = $enc.GetBytes([string]$ch)
            $stream.Write($bytes, 0, $bytes.Length)
            $stream.Flush()
            $gotData = $true
        }

        if (-not $gotData) {
            Start-Sleep -Milliseconds 15
        }
    }
}
catch {
    Write-Host ''
    Write-Host ("[rtt.ps1] " + $_.Exception.Message) -ForegroundColor Red
    exit 1
}
finally {
    if ($null -ne $stream) { try { $stream.Close() } catch { } }
    if ($null -ne $client) { try { $client.Close() } catch { } }
    if ($null -ne $proc -and -not $proc.HasExited) {
        Stop-Process -Id $proc.Id -Force -ErrorAction SilentlyContinue
        $proc.WaitForExit(2000) | Out-Null
    }
    if ($interactive) {
        [Console]::TreatControlCAsInput = $oldCtrlC
    }
    if ($null -ne $oldEncoding) {
        [Console]::OutputEncoding = $oldEncoding
    }
    Pop-Location
}
