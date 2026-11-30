param([ValidateRange(5,120)][int]$DurationSeconds = 60)
$ErrorActionPreference = 'Stop'
$outputDirectory = Join-Path (Split-Path $PSScriptRoot -Parent) 'logs'
New-Item -ItemType Directory -Path $outputDirectory -Force | Out-Null
$sender = Join-Path $env:LOCALAPPDATA 'TouchXSender\TouchXSender.exe'
$otherApplications = @(Get-Process Touch_SmartSetup,Touch_Setup,Touch_Diagnostic,TouchXSender -ErrorAction SilentlyContinue)
if ($otherApplications.Count -gt 0) {
    throw ('Close these Touch applications before the test: ' + (($otherApplications | ForEach-Object { $_.ProcessName }) -join ', '))
}
& $sender --self-test
if ($LASTEXITCODE -ne 0) { throw 'Sender self-test failed.' }
$listener = New-Object System.Net.Sockets.UdpClient
$listener.Client.Bind((New-Object System.Net.IPEndPoint([System.Net.IPAddress]::Loopback,0)))
$port = $listener.Client.LocalEndPoint.Port
$listener.Client.ReceiveTimeout = 250
$process = New-Object System.Diagnostics.Process
$process.StartInfo.FileName = $sender
$process.StartInfo.Arguments = "--host 127.0.0.1 --port $port --rate 100 --duration $DurationSeconds"
$process.StartInfo.UseShellExecute = $false
$process.StartInfo.RedirectStandardOutput = $true
$process.StartInfo.RedirectStandardError = $true
$process.StartInfo.CreateNoWindow = $true
$samples = New-Object System.Collections.Generic.List[object]
$gaps = 0
$outOfOrder = 0
$lastSequence = -1
$maximumGap = 0.0
$watch = [System.Diagnostics.Stopwatch]::StartNew()
$firstAt = -1.0
$lastAt = -1.0
try {
    [void]$process.Start()
    $stdout = $process.StandardOutput.ReadToEndAsync()
    $stderr = $process.StandardError.ReadToEndAsync()
    Write-Output 'CAPTURE STARTED: move the Touch X stylus and press both buttons now. Force output disabled.'
    while ($watch.Elapsed.TotalSeconds -lt ($DurationSeconds+15)) {
        $remote = New-Object System.Net.IPEndPoint([System.Net.IPAddress]::Any,0)
        try { $bytes = $listener.Receive([ref]$remote) }
        catch {
            if ($process.HasExited) { break }
            continue
        }
        $sample = [System.Text.Encoding]::UTF8.GetString($bytes) | ConvertFrom-Json
        if ($sample.type -ne 'touchx_sample') { continue }
        if ($sample.force_output_enabled) { throw 'Unexpected enabled force output.' }
        $now = $watch.Elapsed.TotalSeconds
        if ($firstAt -lt 0) { $firstAt = $now }
        if ($lastAt -ge 0) { $maximumGap = [Math]::Max($maximumGap,$now-$lastAt) }
        $lastAt = $now
        if ($lastSequence -ge 0) {
            if ($sample.seq -le $lastSequence) { $outOfOrder++ }
            else { $gaps += [Math]::Max(0,$sample.seq-$lastSequence-1) }
        }
        $lastSequence = $sample.seq
        $samples.Add($sample)
        if ($samples.Count -eq 1 -or $samples.Count % 10 -eq 0) {
            $ack = @{type='touchx_ack';session=$sample.session;seq=$sample.seq} | ConvertTo-Json -Compress
            $reply = [System.Text.Encoding]::UTF8.GetBytes($ack)
            [void]$listener.Send($reply,$reply.Length,$remote)
        }
    }
    if (-not $process.HasExited) { $process.Kill() }
    $process.WaitForExit()
    $stdout.Result | Set-Content (Join-Path $outputDirectory 'touchx-live-sender.log')
    $stderr.Result | Set-Content (Join-Path $outputDirectory 'touchx-live-sender-errors.log')
    $samples | ForEach-Object { $_ | ConvertTo-Json -Compress -Depth 5 } | Set-Content (Join-Path $outputDirectory 'touchx-live-samples.jsonl')
    $positions = @()
    for ($axis=0; $axis -lt 3; $axis++) {
        $values = @($samples | ForEach-Object { [double]$_.position_m[$axis] * 1000 })
        $range = $values | Measure-Object -Minimum -Maximum
        $positions += @{axis=@('x','y','z')[$axis];minimum_mm=$range.Minimum;maximum_mm=$range.Maximum;range_mm=($range.Maximum-$range.Minimum)}
    }
    $buttons = @($samples | ForEach-Object { [int]$_.buttons } | Sort-Object -Unique)
    $calibrated = @($samples | Where-Object { $_.calibrated }).Count
    $result = [ordered]@{
        timestamp_utc=[DateTime]::UtcNow.ToString('o');samples=$samples.Count
        sender_exit_code=$process.ExitCode;sample_duration_s=($lastAt-$firstAt)
        received_hz=0;max_packet_gap_s=$maximumGap;sequence_gaps=$gaps;out_of_order=$outOfOrder
        position_ranges=$positions;button_masks=$buttons
        calibrated_samples=$calibrated;force_output_enabled=$false
    }
    if ($samples.Count -gt 1 -and $lastAt -gt $firstAt) { $result.received_hz=($samples.Count-1)/($lastAt-$firstAt) }
    $result | ConvertTo-Json -Depth 6 | Set-Content (Join-Path $outputDirectory 'touchx-connection-test.json')
    $result | ConvertTo-Json -Depth 6
    if ($process.ExitCode -ne 0 -or $samples.Count -lt 100) { throw 'Touch X live input test failed; see sender logs.' }
} finally {
    $listener.Close()
    if ($process.Id -and -not $process.HasExited) { $process.Kill() }
    $process.Dispose()
}
