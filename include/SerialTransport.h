#pragma once

#include <Arduino.h>
#include <driver/uart.h>

// ───────────────────────────────────────────────────────────────────────────
//  SerialTransport
//
//  RAII owner of the RS485 UART (UART2): pins, baud, half-duplex driver-enable,
//  the UART driver installation and the event queue.  It deliberately knows
//  nothing about protocols — SerialProtocolManager decides what an event means.
//
//  It does NOT own a task: the protocol loop lives in SerialProtocolManager, so
//  the policy (which protocol is active, when to switch) stays in one place.
// ───────────────────────────────────────────────────────────────────────────

enum class SerialEvent : uint8_t {
    None = 0,       // timeout expired with nothing to report
    Data = 1,       // UART_DATA — bytes are waiting on the stream
    Overflow = 2,   // RX FIFO / ring buffer overrun — the input was flushed
};

class SerialTransport final {
    public:
        static constexpr size_t EVENT_QUEUE_LENGTH = 20;

        SerialTransport(HardwareSerial& port, uart_port_t uart, uint8_t rxPin, uint8_t txPin,
                        uint8_t dirPin, uint32_t baud) noexcept;
        ~SerialTransport();

        SerialTransport(const SerialTransport&) = delete;
        SerialTransport(SerialTransport&&) = delete;
        SerialTransport& operator=(const SerialTransport&) = delete;
        SerialTransport& operator=(SerialTransport&&) = delete;

        // Install the UART driver with the RS485 half-duplex configuration.  Safe
        // to call twice; the second call is a no-op.
        void begin();

        bool isReady() const noexcept { return _ready; }
        HardwareSerial& port() const noexcept { return _port; }

        // Block for at most `timeoutMillis` and report what the UART signalled.
        SerialEvent waitEvent(uint32_t timeoutMillis);

        // Drop whatever is still in the RX buffer.  Used when the active protocol
        // changes: the leftovers belong to the parser being switched out.
        void flushInput() noexcept;

    private:
        HardwareSerial& _port;
        uart_port_t _uart;
        uint8_t _rxPin;
        uint8_t _txPin;
        uint8_t _dirPin;
        uint32_t _baud;
        QueueHandle_t _events;
        bool _ready;
};
