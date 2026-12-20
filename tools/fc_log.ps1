# Read the bring-up firmware's log over USB, and send it one-letter commands.
#
#   .\tools\fc_log.ps1 -Seconds 60                      # show and save a minute of log
#   .\tools\fc_log.ps1 -Seconds 5 -Send c               # checklist summary
#   .\tools\fc_log.ps1 -Port COM5 -Baud 921600          # the Nucleo's ST-LINK port instead
#
# Finds the board by its USB number (1209:0001) when -Port is not given. Saves to build\fc_log.
param(
    [int]$Seconds = 30,
    [string]$Send = '',
    [string]$Port = '',
    [int]$Baud = 115200,
    [switch]$Quiet
)
$ErrorActionPreference = 'Stop'
if (-not $Port) {
    $dev = Get-CimInstance Win32_PnPEntity -Filter "PNPClass='Ports'" |
        Where-Object { $_.PNPDeviceID -match 'VID_1209&PID_0001' } | Select-Object -First 1
    if (-not $dev -or $dev.Name -notmatch '\((COM\d+)\)') {
        Write-Output 'No board found on USB (1209:0001). Is it plugged in and flashed?'
        exit 1
    }
    $Port = $Matches[1]
}
$dir = Join-Path $PSScriptRoot '..\build\fc_log'
New-Item -ItemType Directory -Force $dir | Out-Null
$file = Join-Path $dir ("fc_{0:yyyyMMdd_HHmmss}.txt" -f (Get-Date))
$sp = New-Object System.IO.Ports.SerialPort $Port, $Baud, 'None', 8, 'One'
$sp.DtrEnable = $true   # the board sends only while the port is open and DTR is up
$sp.ReadBufferSize = 65536
$out = New-Object System.IO.StreamWriter $file
try {
    $sp.Open()
    if ($Send) {
        Start-Sleep -Milliseconds 300
        $sp.Write($Send)
    }
    $end = (Get-Date).AddSeconds($Seconds)
    while ((Get-Date) -lt $end) {
        $s = $sp.ReadExisting()
        if ($s) {
            $out.Write($s)
            if (-not $Quiet) { [Console]::Write($s) }
        }
        Start-Sleep -Milliseconds 50
    }
} finally {
    $out.Close()
    if ($sp.IsOpen) { $sp.Close() }
}
Write-Output "`nsaved: $((Resolve-Path $file).Path)"
