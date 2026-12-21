# enter_download_mode.ps1 — put the ESP32-S3 into the ROM boot loader by hand and
# keep it there, so esptool can then connect with `--before no_reset`.
#
# Use it when the board's CH343 auto-reset does not land in the boot loader
# ("Failed to connect to ESP32-S3: No serial data received"):
#
#   .\tools\enter_download_mode.ps1 -Port COM4
#   pio run -t upload --upload-port COM4
#
# The second command needs `upload_flags = --before no_reset` in platformio.ini
# (see spikes/emodbus_probe/platformio.ini), otherwise esptool resets the chip
# again before talking to it.
#
# The sequence is esptool's `classic_reset`: DTR drives IO0, RTS drives EN.

param(
    [string]$Port = 'COM4',
    [int]$Baud = 115200
)

$sp = New-Object System.IO.Ports.SerialPort($Port, $Baud, [System.IO.Ports.Parity]::None, 8, [System.IO.Ports.StopBits]::One)
$sp.Open()

# 1) IO0 high, EN low — hold the chip in reset
$sp.DtrEnable = $false
$sp.RtsEnable = $true
Start-Sleep -Milliseconds 120

# 2) IO0 low, EN high — release; IO0 sampled low => download mode
$sp.DtrEnable = $true
$sp.RtsEnable = $false
Start-Sleep -Milliseconds 60

# 3) IO0 high again.  The ROM keeps waiting for esptool until the next reset.
$sp.DtrEnable = $false
Start-Sleep -Milliseconds 60

$sp.Close()

Write-Output "download mode requested on $Port - now upload with a no-reset esptool"
