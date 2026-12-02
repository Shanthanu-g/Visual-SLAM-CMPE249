$ErrorActionPreference = 'Stop'
$projectRoot = [System.IO.Path]::GetFullPath((Join-Path $PSScriptRoot '..\..'))
$runtimeDirectory = [System.IO.Path]::GetFullPath((Join-Path $projectRoot '.runtime\ubuntu2204'))
$diskPath = Join-Path $runtimeDirectory 'ext4.vhdx'
if (-not (Test-Path -LiteralPath $diskPath -PathType Leaf)) { throw "Missing project virtual disk: $diskPath" }
$registrations = @(Get-ChildItem -LiteralPath 'HKCU:\Software\Microsoft\Windows\CurrentVersion\Lxss' | Where-Object { (Get-ItemProperty -LiteralPath $_.PSPath).DistributionName -eq 'Ubuntu-22.04' })
if ($registrations.Count -ne 1) { throw 'Expected exactly one Ubuntu-22.04 registration. No changes made.' }
$registration = $registrations[0]
$settings = Get-ItemProperty -LiteralPath $registration.PSPath
$previousPath = $settings.BasePath
if ($previousPath.TrimEnd('\') -eq $runtimeDirectory.TrimEnd('\')) {
    Write-Output "Ubuntu already points to $runtimeDirectory"
    exit 0
}
if (Test-Path -LiteralPath (Join-Path $previousPath 'ext4.vhdx')) { throw 'The old disk still exists. Inspect the two locations before changing registration.' }
$backupDirectory = Join-Path $projectRoot 'results\setup'
New-Item -ItemType Directory -Force -Path $backupDirectory | Out-Null
@{ distribution = $settings.DistributionName; registry_key = $registration.Name; previous_base_path = $previousPath; new_base_path = $runtimeDirectory; changed_utc = (Get-Date).ToUniversalTime().ToString('o') } | ConvertTo-Json | Set-Content -LiteralPath (Join-Path $backupDirectory 'wsl-location-repair.json')
Set-ItemProperty -LiteralPath $registration.PSPath -Name BasePath -Value $runtimeDirectory
Write-Output "Updated Ubuntu virtual disk location: $previousPath -> $runtimeDirectory"
