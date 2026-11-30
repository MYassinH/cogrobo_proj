param([ValidateSet('start','stop','status')][string]$Action,[string]$Config)
$ErrorActionPreference='Stop'
$directory=Join-Path $env:LOCALAPPDATA 'CogroboTouchX'
$exe=Join-Path $directory 'TouchXAssisted.exe'
$stopFile=Join-Path $directory 'stop-request'
$owned=@(Get-Process TouchXAssisted -ErrorAction SilentlyContinue | Where-Object { $_.Path -eq $exe })
if ($Action -eq 'status') { if ($owned.Count) { 'Touch X controller running' } else { 'Touch X controller stopped' }; exit 0 }
if ($Action -eq 'stop') {
    New-Item -ItemType Directory -Force -Path $directory | Out-Null
    [System.IO.File]::WriteAllText($stopFile,'stop')
    foreach ($process in $owned) {
        if (-not $process.WaitForExit(5000)) { Stop-Process -Id $process.Id -Force }
    }
    'Touch X controller stopped; forces released.'
    exit 0
}
if ($owned.Count) { foreach ($process in $owned) { $process.PriorityClass='AboveNormal' }; 'Touch X controller already running'; exit 0 }
$other=@(Get-Process Touch_SmartSetup,Touch_Setup,Touch_Diagnostic,TouchXSender -ErrorAction SilentlyContinue)
if ($other.Count) { throw 'Close Touch Smart Setup, Diagnostic, and the telemetry sender before starting haptic control.' }
if (-not (Test-Path -LiteralPath $exe)) { throw 'Run haptic/Install-Windows.ps1 first.' }
if (Test-Path -LiteralPath $stopFile) { Remove-Item -LiteralPath $stopFile }
$child=Start-Process -FilePath $exe -ArgumentList @('--config',('"'+$Config+'"')) -PassThru
$child.PriorityClass='AboveNormal'
Start-Sleep -Seconds 1
if ($child.HasExited) { throw "Touch X controller exited ($($child.ExitCode)); see $directory\assisted.log" }
"Touch X controller started, PID $($child.Id)"
