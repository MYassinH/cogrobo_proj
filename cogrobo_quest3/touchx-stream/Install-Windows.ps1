$ErrorActionPreference = 'Stop'
$install = Join-Path $env:LOCALAPPDATA 'TouchXSender'
$compiler = Join-Path $env:WINDIR 'Microsoft.NET\Framework64\v4.0.30319\csc.exe'
if (-not (Test-Path -LiteralPath $compiler)) { throw '.NET Framework x64 compiler is unavailable.' }
New-Item -ItemType Directory -Path $install -Force | Out-Null
Copy-Item -LiteralPath (Join-Path $PSScriptRoot 'TouchXSender.cs') -Destination $install -Force
Copy-Item -LiteralPath (Join-Path $PSScriptRoot 'receiver.py') -Destination $install -Force
Copy-Item -LiteralPath (Join-Path $PSScriptRoot 'README.txt') -Destination $install -Force
$exe = Join-Path $install 'TouchXSender.exe'
& $compiler /nologo /target:exe /platform:x64 /optimize+ /r:System.Web.Extensions.dll "/out:$exe" (Join-Path $install 'TouchXSender.cs')
if ($LASTEXITCODE -ne 0) { throw 'Touch X Sender compilation failed.' }
& $exe --self-test
if ($LASTEXITCODE -ne 0) { throw 'Touch X Sender self-test failed.' }
$launcher = Join-Path $install 'Start Sender.cmd'
@'
@echo off
cd /d "%~dp0"
TouchXSender.exe --host 10.10.178.229 --port 5005 --rate 100
pause
'@ | Set-Content -LiteralPath $launcher -Encoding ASCII
$shell = New-Object -ComObject WScript.Shell
$desktop = [Environment]::GetFolderPath('Desktop')
$shortcut = $shell.CreateShortcut((Join-Path $desktop 'Touch X Sender.lnk'))
$shortcut.TargetPath = $env:ComSpec
$shortcut.Arguments = '/c ""' + $launcher + '""'
$shortcut.WorkingDirectory = $install
$shortcut.Description = 'Stream Touch X telemetry to 10.10.178.229:5005. Q stops.'
$shortcut.Save()
Copy-Item -LiteralPath (Join-Path $install 'receiver.py') -Destination (Join-Path $env:USERPROFILE 'Downloads\touchx_receiver.py') -Force
Write-Host "Installed: $exe"
Write-Host "Desktop shortcut: $desktop\Touch X Sender.lnk"
Write-Host "Linux receiver: $env:USERPROFILE\Downloads\touchx_receiver.py"
