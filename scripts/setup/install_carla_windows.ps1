$ErrorActionPreference = 'Stop'
$projectRoot = [System.IO.Path]::GetFullPath((Join-Path $PSScriptRoot '..\..'))
$runtimeDirectory = Join-Path $projectRoot '.runtime\carla'
$archivePath = Join-Path $runtimeDirectory 'CARLA_0.9.15.zip'
$installDirectory = Join-Path $runtimeDirectory 'CARLA_0.9.15'
$serverPath = Join-Path $installDirectory 'WindowsNoEditor\CarlaUE4.exe'
New-Item -ItemType Directory -Force -Path $runtimeDirectory | Out-Null
if (-not (Test-Path -LiteralPath $archivePath)) {
    & curl.exe --location --fail --retry 5 --continue-at - --output "$archivePath.part" 'https://downloads.carlasim.com/Windows/CARLA_0.9.15.zip'
    if ($LASTEXITCODE -ne 0) { throw 'CARLA download failed; the partial file can be resumed.' }
    Move-Item -LiteralPath "$archivePath.part" -Destination $archivePath
}
if (-not (Test-Path -LiteralPath $serverPath)) {
    New-Item -ItemType Directory -Force -Path $installDirectory | Out-Null
    & tar.exe -xf $archivePath -C $installDirectory
    if ($LASTEXITCODE -ne 0) { throw 'CARLA extraction failed.' }
}
if (-not (Test-Path -LiteralPath $serverPath)) { throw 'The CARLA executable is missing after extraction.' }
Write-Output "CARLA server ready: $serverPath"
