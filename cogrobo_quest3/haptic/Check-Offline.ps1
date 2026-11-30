param([switch]$ReadDeviceRating)
$ErrorActionPreference='Stop'
$project=Split-Path $PSScriptRoot -Parent
New-Item -ItemType Directory -Force -Path (Join-Path $project 'logs') | Out-Null
$compiler=Join-Path $env:WINDIR 'Microsoft.NET\Framework64\v4.0.30319\csc.exe'
$tests=Join-Path $project 'logs\TouchXContinuousChecks.exe'
$probe=Join-Path $project 'logs\TouchXRatingReadOnly.exe'
# These outputs are separate test executables. This script does not install
# or start the live TouchXAssisted executable used by the operator launcher.
& $compiler /nologo /target:exe /platform:x64 /optimize+ /r:System.Web.Extensions.dll "/out:$tests" (Join-Path $PSScriptRoot 'TouchXAssisted.cs')
if($LASTEXITCODE -ne 0){throw 'Offline controller compilation failed'}
# --self-test returns before SDK initialization or any hardware calls.
& $tests --self-test
if($LASTEXITCODE -ne 0){throw 'Offline force-model tests failed'}
& $compiler /nologo /target:exe /platform:x64 /optimize+ "/out:$probe" (Join-Path $PSScriptRoot 'Read-Continuous-Rating.cs')
if($LASTEXITCODE -ne 0){throw 'Read-only capability probe compilation failed'}
if($ReadDeviceRating){
 if(Get-Process TouchXAssisted -ErrorAction SilentlyContinue){throw 'Stop the live adapter before capability reading'}
 # This diagnostic only disables output and reads SDK capability constants.
 & $probe
 if($LASTEXITCODE -ne 0){throw 'SDK capability reading failed'}
}
