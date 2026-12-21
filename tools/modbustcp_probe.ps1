# modbustcp_probe.ps1 — raw Modbus TCP probe for the ESP32 spike.
#
# Talks straight to the ESP32's Modbus TCP server (no adapter, no GoWater) and
# decodes the water-tank registers, so the transport can be proven on its own.
#
#   .\tools\modbustcp_probe.ps1 -Target 192.168.1.42
#   .\tools\modbustcp_probe.ps1 -Target watertank.local      # needs mDNS/Bonjour
#
# The unit id is echoed by the server, so 77 (the RTU slave id) is used to stay
# consistent with the register documentation.

param(
    [string]$Target = 'watertank.local',
    [int]$Port = 502,
    [int]$UnitId = 77
)

function Read-Exact {
    param($Stream, [int]$Count)
    $buffer = New-Object byte[] $Count
    $read = 0
    while ($read -lt $Count) {
        $n = $Stream.Read($buffer, $read, $Count - $read)
        if ($n -le 0) { throw "connection closed after $read of $Count bytes" }
        $read += $n
    }
    return $buffer
}

function Get-Registers {
    param($Data)
    $values = @()
    for ($i = 0; $i + 1 -lt $Data.Length; $i += 2) {
        # [int] BEFORE the shift: -shl on a [byte] is done in byte arithmetic and
        # truncates (0x76 -shl 8 = 0), which silently zeroes every high byte.
        $values += (([int]$Data[$i] -shl 8) -bor [int]$Data[$i + 1])
    }
    return $values
}

function Invoke-Read {
    param($Stream, [byte]$Function, [uint16]$Start, [uint16]$Quantity, [uint16]$Transaction)
    $frame = [byte[]]@(
        [byte]($Transaction -shr 8), [byte]($Transaction -band 0xFF), 0, 0, 0, 6,
        [byte]$UnitId, $Function,
        [byte]($Start -shr 8), [byte]($Start -band 0xFF),
        [byte]($Quantity -shr 8), [byte]($Quantity -band 0xFF)
    )
    $Stream.Write($frame, 0, $frame.Length)
    $Stream.Flush()

    $header = Read-Exact $Stream 9          # MBAP + fc + byte count
    $declared = ($header[0] -shl 8) -bor $header[1]
    if ($declared -ne $Transaction) { throw ("transaction id mismatch: {0} != {1}" -f $declared, $Transaction) }
    if ($header[7] -ne $Function) {
        throw ("exception response 0x{0:X2} code 0x{1:X2}" -f $header[7], $header[8])
    }

    $byteCount = $header[8]
    $data = Read-Exact $Stream $byteCount
    return ,(Get-Registers $data)
}

$client = New-Object System.Net.Sockets.TcpClient
try {
    $client.Connect($Target, $Port)
} catch {
    Write-Output ("BLAD: nie moge polaczyc z {0}:{1} -> {2}" -f $Target, $Port, $_.Exception.Message)
    exit 1
}
$client.NoDelay = $true
$stream = $client.GetStream()

Write-Output ("polaczony z {0}:{1} (unit id {2})" -f $Target, $Port, $UnitId)

# ── WATER_TANK_STATUS : input registers 0..5 ────────────────────────────────
$status = Invoke-Read $stream 4 0 6 1
$top = $status[0]; $bottom = $status[1]
Write-Output '--- WATER_TANK_STATUS (FC 04, regs 0..5) ---'
Write-Output ("  reg0 top     : status {0}, {1:N1} C" -f [int]($top / 10000), ((($top % 10000) / 10.0)))
Write-Output ("  reg1 bottom  : status {0}, {1:N1} C" -f [int]($bottom / 10000), ((($bottom % 10000) / 10.0)))
Write-Output ("  reg2 relay   : {0}" -f $status[2])
Write-Output ("  reg3 boiler  : setpoint {0} C, given {1} C" -f ($status[3] -shr 8), ($status[3] -band 0xFF))
Write-Output ("  reg4 progress: {0}" -f $status[4])
Write-Output ("  reg5 requests: {0}" -f $status[5])

# ── RULE STATE : input registers 6..23 ──────────────────────────────────────
$rules = Invoke-Read $stream 4 6 18 2
Write-Output '--- RULE STATE (FC 04, regs 6..23) ---'
Write-Output ("  running mask : 0x{0:X4}" -f $rules[0])
Write-Output ("  enabled mask : 0x{0:X4}" -f $rules[1])
$states = @('DISABLED', 'IDLE', 'RUNNING', 'COMPLETED', 'TRIPPED')
for ($bit = 0; $bit -lt 16; $bit++) {
    if ($rules[2 + $bit] -ne 0) {
        Write-Output ("  bit {0,2} (0x{1:X4}) : {2}" -f $bit, (1 -shl $bit), $states[[int]$rules[2 + $bit]])
    }
}

# ── CONFIG / TRANSPORT : holding registers ─────────────────────────────────
$cfg = Invoke-Read $stream 3 256 2 3
Write-Output '--- CONFIG (FC 03, regs 256..257: debug) ---'
Write-Output ("  debug pot step: {0}, relay: {1}" -f $cfg[0], $cfg[1])
$mode = Invoke-Read $stream 3 300 1 4
Write-Output ("  transport mode: {0}  (0 = Modbus RTU, 1 = native console)" -f $mode[0])

$client.Close()
Write-Output 'OK - transport dziala'
