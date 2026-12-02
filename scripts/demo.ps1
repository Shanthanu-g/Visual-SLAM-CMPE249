param([ValidateSet('clear','night','rain','fog','night_rain','night_fog','rain_fog','storm','blackout_short','blackout_long')][string]$Condition='storm', [string]$OutputDirectory)
$ErrorActionPreference = 'Stop'
$root = (Resolve-Path (Join-Path $PSScriptRoot '..')).Path
& (Join-Path $PSScriptRoot 'start_carla.ps1')
$deadline = [DateTime]::UtcNow.AddSeconds(120)
do {
    $socket = [Net.Sockets.TcpClient]::new()
    try { $socket.Connect('127.0.0.1', 2000); break }
    catch { Start-Sleep -Milliseconds 500 }
    finally { $socket.Dispose() }
    if ([DateTime]::UtcNow -gt $deadline) { throw 'CARLA did not open port 2000 within two minutes.' }
} while ($true)
Push-Location $root
try {
    $extra = @()
    if ($OutputDirectory) { $extra = @('--output', $OutputDirectory) }
    & wsl.exe --distribution Ubuntu-22.04 --user root --exec bash scripts/run_carla.sh pair --urban $Condition --no-video @extra
    exit $LASTEXITCODE
} finally { Pop-Location }
