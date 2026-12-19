#pragma once

#include <cstdint>

#include "TransportMode.h"

class Stream;

// ───────────────────────────────────────────────────────────────────────────
//  Which protocol is currently driving the RS485 UART.
//
//  One protocol at a time — there is no byte-level demultiplexing.  The
//  protocols themselves own their parsing; the transport only tells them that
//  bytes have arrived (see SerialProtocolManager).
// ───────────────────────────────────────────────────────────────────────────

enum class SerialProtocolId : uint8_t {
    None = 0,        // no switch requested
    Modbus = 1,      // ModbusDriver      (transport mode "modbus")
    Console = 2,     // ConsoleProtocol   (transport mode "serial")
};

inline SerialProtocolId protocolForMode(TransportMode mode) {
    return (mode == TransportMode::Serial) ? SerialProtocolId::Console
                                           : SerialProtocolId::Modbus;
}

inline TransportMode modeForProtocol(SerialProtocolId id) {
    return (id == SerialProtocolId::Console) ? TransportMode::Serial
                                             : TransportMode::Modbus;
}

// ───────────────────────────────────────────────────────────────────────────
//  ISerialProtocol
//
//  A strategy for the RS485 port.  The protocol owns its own parsing and reads
//  the Stream itself — it cannot be fed bytes, because the Modbus library
//  drains `m_stream->available()` (epsilonrt/Modbus-Serial 2.0.5) and exposes
//  no "here are some bytes" entry point.
//
//  A protocol may *ask* to hand the port over by returning a target from
//  pendingSwitch(); SerialProtocolManager owns the actual policy and does the
//  switching.  `None` means "no request".
// ───────────────────────────────────────────────────────────────────────────

class ISerialProtocol {
    public:
        virtual ~ISerialProtocol() = default;

        virtual SerialProtocolId id() const = 0;

        // Data arrived.  `in` is the byte source, `out` the same port for replies
        // (Stream and Print are separate bases of HardwareSerial, so both are
        // passed explicitly).  The protocol does its own reading and framing.
        virtual void onSerialData(Stream& in, Print& out) = 0;

        // Called after this protocol becomes / stops being the active one.
        virtual void onActivate() {}
        virtual void onDeactivate() {}

        // A request to switch the port away, raised while parsing (a master wrote
        // the Modbus selector, or the console received `MODE …`).  Not const: it
        // reads the register map.
        virtual SerialProtocolId pendingSwitch() { return SerialProtocolId::None; }
};
