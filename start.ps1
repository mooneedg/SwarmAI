param([switch]$NoBrowser, [int]$SmokeTestSeconds = 0, [switch]$Background)
$ErrorActionPreference = 'Stop'
Set-Location -LiteralPath $PSScriptRoot
$python = Join-Path $PSScriptRoot '.venv\Scripts\python.exe'
if (!(Test-Path -LiteralPath $python)) {
    throw 'Install dependencies first. See README.md.'
}
$launcherArgs = @('-m', 'backend.launcher')
if ($NoBrowser) { $launcherArgs += '--no-browser' }
if ($SmokeTestSeconds -gt 0) { $launcherArgs += @('--smoke-test-seconds', "$SmokeTestSeconds") }
if ($Background -and $SmokeTestSeconds -eq 0) { $launcherArgs += '--background' }
& $python @launcherArgs
exit $LASTEXITCODE
