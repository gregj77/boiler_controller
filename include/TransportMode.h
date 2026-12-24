#pragma once

#include <cstdint>

// ───────────────────────────────────────────────────────────────────────────
//  Which protocol owns the RS485 UART (UART2).
//
//  The port carries exactly one protocol at a time — there is no byte-level
//  demultiplexing.  The mode is selected by holding register 300 (0 = Modbus,
//  1 = native console) and is persisted in NVS, so it survives a reboot.
//
//  The USB debug console (UART0) always accepts the same commands, which is
//  the escape hatch: whatever the RS485 port is doing, `MODE MODBUS` typed on
//  the USB console brings the device back to Modbus RTU.
//
//  See communication_interface.md §4.10 and §7.
// ───────────────────────────────────────────────────────────────────────────

enum class TransportMode : uint8_t {
    Modbus = 0,   // Modbus RTU slave (holding register 300 = 0, the default)
    Serial = 1,   // native serial console  (holding register 300 = 1)
};

// Canonical lower-case name, used by both the log and the console's MODE? reply.
inline const char* transportModeName(TransportMode mode) {
    return (mode == TransportMode::Serial) ? "serial" : "modbus";
}
