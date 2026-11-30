$ErrorActionPreference = 'Stop'
$receiver = Start-Job -ScriptBlock {
    $sock = New-Object System.Net.Sockets.UdpClient(5005)
    $sock.Client.ReceiveTimeout = 1000
    $count = 0
    $first = $null
    $deadline = [DateTime]::UtcNow.AddSeconds(10)
    try {
        while ([DateTime]::UtcNow -lt $deadline) {
            $source = New-Object System.Net.IPEndPoint([System.Net.IPAddress]::Any,0)
            try { $bytes = $sock.Receive([ref]$source) } catch { continue }
            $sample = [System.Text.Encoding]::UTF8.GetString($bytes) | ConvertFrom-Json
            $count++
            if (-not $first) { $first = $sample }
            $ack = @{type='touchx_ack';session=$sample.session;seq=$sample.seq} | ConvertTo-Json -Compress
            $reply = [System.Text.Encoding]::UTF8.GetBytes($ack)
            [void]$sock.Send($reply,$reply.Length,$source)
        }
    } finally { $sock.Close() }
    "Local receiver collected $count live device samples."
    if ($first) { $first | ConvertTo-Json -Compress }
    if ($count -lt 100) { throw 'Fewer than 100 live samples received.' }
}
try {
    Start-Sleep -Seconds 2
    & "$env:LOCALAPPDATA\TouchXSender\TouchXSender.exe" --host 127.0.0.1 --duration 5
    $senderExit = $LASTEXITCODE
    Receive-Job $receiver -Wait
    if ($senderExit -ne 0) { throw "Live sender test failed ($senderExit)." }
} finally {
    Stop-Job $receiver -ErrorAction SilentlyContinue
    Remove-Job $receiver -Force -ErrorAction SilentlyContinue
}
