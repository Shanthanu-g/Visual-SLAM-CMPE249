$ErrorActionPreference = 'Stop'
$projectRoot = [System.IO.Path]::GetFullPath((Join-Path $PSScriptRoot '..'))
$serverPath = Join-Path $projectRoot '.runtime\carla\CARLA_0.9.15\WindowsNoEditor\CarlaUE4.exe'
$logDirectory = Join-Path $projectRoot 'results\setup'
New-Item -ItemType Directory -Force -Path $logDirectory | Out-Null
$existing = Get-CimInstance Win32_Process -Filter "Name='CarlaUE4-Win64-Shipping.exe'" | Where-Object { $_.ExecutablePath -like "$projectRoot\*" -and $_.CommandLine -match '\-carla-rpc-port=2000\b' }
if ($existing) {
    Write-Output "Project CARLA server already running: $($existing.ProcessId)"
    exit 0
}
if (-not (Test-Path -LiteralPath $serverPath)) { throw 'Install CARLA with scripts/setup/install_carla_windows.ps1 first.' }
$process = Start-Process -FilePath $serverPath -WorkingDirectory (Split-Path $serverPath) -WindowStyle Hidden -PassThru -ArgumentList @('/Game/Carla/Maps/Town02', '-RenderOffScreen', '-quality-level=Epic', '-ResX=640', '-ResY=360', '-nosound', '-unattended', '-carla-rpc-port=2000', '-log') -RedirectStandardOutput (Join-Path $logDirectory 'carla-server.stdout.log') -RedirectStandardError (Join-Path $logDirectory 'carla-server.stderr.log')
@{ pid = $process.Id; executable = $serverPath; started_utc = (Get-Date).ToUniversalTime().ToString('o'); port = 2000 } | ConvertTo-Json | Set-Content -LiteralPath (Join-Path $logDirectory 'carla-server.json')
Write-Output "Started CARLA launcher PID $($process.Id)."
