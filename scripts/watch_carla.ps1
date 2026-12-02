param([ValidateSet('clear','storm')][string]$Urban)
$ErrorActionPreference = 'Stop'
$project = (Resolve-Path (Join-Path $PSScriptRoot '..')).Path
$exe = Join-Path $project '.runtime\carla\CARLA_0.9.15\WindowsNoEditor\CarlaUE4.exe'
# Reserve a separate RPC port so a live session can coexist with a benchmark.
$port = 2010
$running = Get-CimInstance Win32_Process -Filter "Name='CarlaUE4-Win64-Shipping.exe'" | Where-Object {
    $_.ExecutablePath -like "$project\*" -and $_.CommandLine -match '\-carla-rpc-port=2010\b'
}
if (-not $running) {
    $process = Start-Process -FilePath $exe -WorkingDirectory (Split-Path $exe) -WindowStyle Normal -PassThru -ArgumentList @('/Game/Carla/Maps/Town02','-windowed','-ResX=1280','-ResY=720','-quality-level=Epic','-nosound','-carla-rpc-port=2010')
    Write-Host "Opening the CARLA spectator window (PID $($process.Id))."
}
$deadline = [DateTime]::UtcNow.AddSeconds(100)
do {
    $socket = [System.Net.Sockets.TcpClient]::new()
    try { $socket.Connect('127.0.0.1', $port); break } catch { Start-Sleep -Milliseconds 500 } finally { $socket.Dispose() }
    if ([DateTime]::UtcNow -gt $deadline) { throw 'The visible CARLA server did not open its RPC port.' }
} while ($true)
$runner = (Join-Path $PSScriptRoot 'run_carla.sh').Replace('\','/')
$linuxPath = '/mnt/' + $runner.Substring(0,1).ToLowerInvariant() + $runner.Substring(2)
$extra = @()
if ($Urban) { $extra = @('--urban', $Urban) }
& wsl.exe --distribution Ubuntu-22.04 --user root --exec bash $linuxPath live --port $port @extra
exit $LASTEXITCODE
