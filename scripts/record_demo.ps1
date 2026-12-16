param([switch]$Check)
$ErrorActionPreference = 'Stop'
$root = (Resolve-Path (Join-Path $PSScriptRoot '..')).Path
$replay = Join-Path $root 'docs\urban_replay.mp4'
$plot = Join-Path $root 'docs\urban_storm.png'
foreach ($file in @($replay, $plot)) {
    if (-not (Test-Path -LiteralPath $file -PathType Leaf)) { throw "Missing demo media: $file" }
    Write-Output $file
}
if (-not $Check) {
    Invoke-Item -LiteralPath $replay
    Invoke-Item -LiteralPath $plot
}
