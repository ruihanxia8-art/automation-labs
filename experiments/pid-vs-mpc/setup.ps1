# Fetch the upstream simulator this experiment is based on.
# Pinned to the commit whose behaviour the recorded results describe.
param(
  [string]$Dest = (Join-Path $PSScriptRoot 'upstream')
)

$ErrorActionPreference = 'Stop'
$url = 'https://github.com/KoKoLates/differential-wheeled-robots.git'
$commit = '3be876867d9a914113f05187b19a8d82c31b96fa'

if (-not (Test-Path (Join-Path $Dest '.git'))) {
  Write-Host "cloning $url"
  git clone --quiet $url $Dest
} else {
  Write-Host "reusing existing checkout at $Dest"
}

git -C $Dest checkout --quiet $commit
Write-Host "upstream ready at $Dest (commit $commit)"
Write-Host "next: python metrics.py --path square"
