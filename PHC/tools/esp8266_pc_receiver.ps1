param(
    [Parameter(Mandatory = $true)]
    [string]$PortName
)

# 电脑端 ESP-01S：USB 转串口接 TX/RX/GND，115200、8N1。
# 模块建立 PHC 热点，串口输出只显示还原后的电机 CSV。
$serial = [System.IO.Ports.SerialPort]::new($PortName, 115200, 'None', 8, 'One')
$serial.ReadTimeout = 100
$serial.WriteTimeout = 1000
$serial.NewLine = "`r`n"

function Send-AT([string]$command, [int]$timeoutMs = 1500) {
    $serial.DiscardInBuffer()
    $serial.Write("$command`r`n")
    $reply = [System.Text.StringBuilder]::new()
    $timer = [System.Diagnostics.Stopwatch]::StartNew()
    while ($timer.ElapsedMilliseconds -lt $timeoutMs) {
        try { [void]$reply.Append([char]$serial.ReadByte()) }
        catch [System.TimeoutException] { continue }
        $text = $reply.ToString()
        if ($text.Contains("`r`nOK`r`n") -or $text.StartsWith("OK`r`n")) { return $text }
        if ($text.Contains("`r`nERROR`r`n") -or $text.Contains("`r`nFAIL`r`n")) {
            throw "$command failed: $text"
        }
    }
    throw "$command timeout: $($reply.ToString())"
}

try {
    $serial.Open()
    Start-Sleep -Milliseconds 700
    $connected = $false
    for ($i = 0; $i -lt 3; $i++) {
        try { [void](Send-AT 'AT' 600); $connected = $true; break }
        catch { Start-Sleep -Milliseconds 300 }
    }
    if (-not $connected) { throw 'ESP-01S did not respond to AT at 115200 baud.' }

    [void](Send-AT 'ATE0')
    [void](Send-AT 'AT+CWMODE_CUR=2')
    [void](Send-AT 'AT+CWSAP_CUR="PHC","12345678",1,3')
    try { [void](Send-AT 'AT+CIPSERVER=0') } catch { }
    [void](Send-AT 'AT+CIPMUX=1')
    [void](Send-AT 'AT+CIPSERVER=1,3333')
    $ip = Send-AT 'AT+CIPAP_CUR?'
    if (-not $ip.Contains('192.168.4.1')) {
        throw "AP IP differs from STM32 target 192.168.4.1: $ip"
    }
    Write-Host 'PHC Wi-Fi ready at 192.168.4.1:3333. Waiting for motor data; Ctrl+C to stop.'

    # AT 多连接服务端使用 +IPD,<id>,<length>:<payload>，按长度取出原始数据。
    $buffer = [System.Collections.Generic.List[byte]]::new()
    $prefix = [System.Text.Encoding]::ASCII.GetBytes('+IPD,')
    while ($true) {
        try { $buffer.Add([byte]$serial.ReadByte()) }
        catch [System.TimeoutException] { continue }

        while ($buffer.Count -ge 5) {
            $start = -1
            for ($i = 0; $i -le $buffer.Count - 5; $i++) {
                $match = $true
                for ($j = 0; $j -lt 5; $j++) {
                    if ($buffer[$i + $j] -ne $prefix[$j]) { $match = $false; break }
                }
                if ($match) { $start = $i; break }
            }
            if ($start -lt 0) {
                if ($buffer.Count -gt 4) { $buffer.RemoveRange(0, $buffer.Count - 4) }
                break
            }
            if ($start -gt 0) { $buffer.RemoveRange(0, $start) }
            $colon = -1
            for ($i = 5; $i -lt $buffer.Count; $i++) {
                if ($buffer[$i] -eq 58) { $colon = $i; break }
                if ($i -gt 20) { $buffer.RemoveAt(0); break }
            }
            if ($colon -lt 0) { break }
            $header = [System.Text.Encoding]::ASCII.GetString($buffer.GetRange(0, $colon).ToArray())
            if ($header -notmatch '^\+IPD,\d+,(\d+)$') { $buffer.RemoveAt(0); continue }
            $length = [int]$Matches[1]
            if ($length -gt 2048) { $buffer.RemoveAt(0); continue }
            if ($buffer.Count -lt $colon + 1 + $length) { break }
            $payload = $buffer.GetRange($colon + 1, $length).ToArray()
            [Console]::Write([System.Text.Encoding]::ASCII.GetString($payload))
            $buffer.RemoveRange(0, $colon + 1 + $length)
        }
    }
}
finally {
    if ($serial.IsOpen) { $serial.Close() }
    $serial.Dispose()
}
