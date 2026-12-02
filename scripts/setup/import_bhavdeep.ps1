param([string]$archivePath = (Join-Path $env:USERPROFILE 'Downloads\bhavdeep-evaluation.zip'))
$ErrorActionPreference = 'Stop'
Add-Type -AssemblyName System.IO.Compression.FileSystem
$projectRoot = [System.IO.Path]::GetFullPath((Join-Path $PSScriptRoot '..\..'))

$stageRoot = Join-Path $projectRoot ('.runtime\incoming\bhavdeep-' + (Get-Date).ToUniversalTime().ToString('yyyyMMddTHHmmssZ'))
$stagePrefix = [System.IO.Path]::GetFullPath($stageRoot).TrimEnd('\') + '\'
$archive = [System.IO.Compression.ZipFile]::OpenRead($archivePath)
try {
    foreach ($entry in $archive.Entries) {
        $target = [System.IO.Path]::GetFullPath((Join-Path $stageRoot $entry.FullName))
        if (-not $target.StartsWith($stagePrefix, [System.StringComparison]::OrdinalIgnoreCase)) { throw 'Archive path escapes staging directory.' }
    }
} finally { $archive.Dispose() }
[System.IO.Compression.ZipFile]::ExtractToDirectory($archivePath, $stageRoot)
$files = [ordered]@{
    'docs/experiment_protocol.md' = 'docs/experiment_protocol.md'
    'configs/experiment_matrix.json' = 'configs/experiment_matrix.proposed.json'
    'src/carla_demo/analysis.py' = 'src/carla_demo/analysis.py'
    'scripts/analyze_carla.py' = 'scripts/analyze_carla.py'
    'tests/make_fixtures.py' = 'tests/make_fixtures.py'
    'tests/test_analysis.py' = 'tests/test_analysis.py'
}
foreach ($destination in $files.Values) {
    if (Test-Path -LiteralPath (Join-Path $projectRoot $destination)) { throw "Import target already exists; inspect before replacing: $destination" }
}
foreach ($source in $files.Keys) {
    $destination = Join-Path $projectRoot $files[$source]
    New-Item -ItemType Directory -Force -Path (Split-Path $destination) | Out-Null
    Copy-Item -LiteralPath (Join-Path $stageRoot $source) -Destination $destination
}
@{ archive_sha256 = (Get-FileHash -LiteralPath $archivePath -Algorithm SHA256).Hash; staged_original = $stageRoot; imported = $files; skipped = @('src/carla_demo/__init__.py'); imported_utc = (Get-Date).ToUniversalTime().ToString('o') } | ConvertTo-Json -Depth 4 | Set-Content -LiteralPath (Join-Path $projectRoot 'results\setup\bhavdeep-import.json')
Write-Output "Imported reviewed evaluation files. Original preserved at: $stageRoot"
