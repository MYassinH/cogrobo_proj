$ErrorActionPreference='Stop'
if (Get-Process TouchXAssisted -ErrorAction SilentlyContinue) { throw 'Stop Touch X Assisted before rebuilding it.' }
$destination=Join-Path $env:LOCALAPPDATA 'CogroboTouchX'
New-Item -ItemType Directory -Force -Path $destination | Out-Null
$compiler=Join-Path $env:WINDIR 'Microsoft.NET\Framework64\v4.0.30319\csc.exe'
$source=Join-Path $PSScriptRoot 'TouchXAssisted.cs'
$exe=Join-Path $destination 'TouchXAssisted.exe'
& $compiler /nologo /target:exe /platform:x64 /optimize+ /r:System.Web.Extensions.dll "/out:$exe" $source
if ($LASTEXITCODE -ne 0) { throw 'Touch X Assisted compilation failed.' }
& $exe --self-test
if ($LASTEXITCODE -ne 0) { throw 'Touch X force-model tests failed.' }
Write-Output "Installed optional controller: $exe"
