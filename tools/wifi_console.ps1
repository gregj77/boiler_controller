<#
wifi_console.ps1 — send native-console commands to the boiler controller over a COM port.

The WiFi credentials deliberately live outside the Modbus register map (README §5.1),
so the console is the only way in.  It is reachable in *every* transport mode on the
USB port (UART0) and, while the transport mode is `serial`, on the RS485 port too.

Examples
  # read-only look (nothing is changed)
  .\tools\wifi_console.ps1 -Command 'PING','MODE?','WIFI?','NET?'

  # change the network — SSID 1..32 bytes without spaces, passphrase = the rest of the line
  .\tools\wifi_console.ps1 -Command 'WIFI SET MyNet super-secret','WIFI ON' -Watch 15

  # forget the credentials and disable the link
  .\tools\wifi_console.ps1 -Command 'WIFI CLEAR'

  # also show the boot log (pulses reset first)
  .\tools\wifi_console.ps1 -Reset -Watch 12
#>
param(
    [string]$Port = 'COM4',
    [int]$Baud = 115200,
    [string[]]$Command,
    [int]$WaitMillis = 900,     # how long to collect the reply to one command
    [int]$Watch = 0,            # extra seconds of free-running log (boot banner, [NET] lines)
    [switch]$Reset              # pulse EN before talking, to catch the boot log
)

function Read-For {
    param($Stream, [int]$Millis)
    $buffer = ''
    $end = (Get-Date).AddMilliseconds($Millis)
    while ((Get-Date) -lt $end) {
        try { $buffer += $Stream.ReadExisting() } catch {}
        Start-Sleep -Milliseconds 60
    }
    return $buffer
}

try {
    $sp = New-Object System.IO.Ports.SerialPort($Port, $Baud,
              [System.IO.Ports.Parity]::None, 8, [System.IO.Ports.StopBits]::One)
    $sp.ReadTimeout = 300
    $sp.Handshake = [System.IO.Ports.Handshake]::None
    $sp.DtrEnable = $false
    $sp.RtsEnable = $false
    $sp.Open()
    Start-Sleep -Milliseconds 300
    $sp.DiscardInBuffer()

    if ($Reset) {
        # classic ESP32 reset pulse on EN (RTS)
        $sp.RtsEnable = $true
        Start-Sleep -Milliseconds 150
        $sp.RtsEnable = $false
        Write-Output '--- boot ---'
        Write-Output ((Read-For $sp 4000).Trim())
    }

    foreach ($line in $Command) {
        $sp.DiscardInBuffer()
        $sp.Write($line + "`r`n")            # CRLF: accepted by every firmware revision
        $reply = (Read-For $sp $WaitMillis).Trim()
        Write-Output ("> $line")
        if ([string]::IsNullOrWhiteSpace($reply)) { Write-Output '  (brak odpowiedzi)' }
        else { Write-Output ("  " + ($reply -replace "`r`n", "`n  ")) }
    }

    if ($Watch -gt 0) {
        Write-Output "--- log ($Watch s) ---"
        Write-Output ((Read-For $sp ($Watch * 1000)).Trim())
    }

    $sp.Close()
} catch {
    Write-Output ("BLAD: " + $_.Exception.Message)
    Write-Output "Zamknij monitor na $Port (Ctrl+C) i sprobuj ponownie."
}
