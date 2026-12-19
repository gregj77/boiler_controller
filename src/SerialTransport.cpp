#include "SerialTransport.h"

#include <ArduinoLog.h>

SerialTransport::SerialTransport(HardwareSerial& port, uart_port_t uart, uint8_t rxPin,
                                 uint8_t txPin, uint8_t dirPin, uint32_t baud) noexcept
: _port(port)
, _uart(uart)
, _rxPin(rxPin)
, _txPin(txPin)
, _dirPin(dirPin)
, _baud(baud)
, _events(nullptr)
, _ready(false) {}

SerialTransport::~SerialTransport() {
    if (_ready) {
        uart_driver_delete(_uart);
        _ready = false;
    }
}

void SerialTransport::begin() {
    if (_ready) {
        return;
    }

    // The Arduino port has to exist first: the Modbus protocol keeps a pointer to
    // this very Stream, and we replace the driver HardwareSerial installed with our
    // own event-queue configuration right after.
    _port.begin(_baud, SERIAL_8N1, _rxPin, _txPin);

    uart_driver_delete(_uart);

    uart_config_t uart_config = {
        .baud_rate = static_cast<int>(_baud),
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_XTAL,
    };

    if (uart_driver_install(_uart, 1024, 0, EVENT_QUEUE_LENGTH, &_events, 0) != ESP_OK) {
        Log.errorln("[TRANSPORT] Cannot install the UART%d driver", static_cast<int>(_uart));
        _events = nullptr;
        return;
    }

    uart_param_config(_uart, &uart_config);
    uart_set_pin(_uart, _txPin, _rxPin, _dirPin, UART_PIN_NO_CHANGE);
    uart_set_mode(_uart, UART_MODE_RS485_HALF_DUPLEX);

    _ready = true;

    Log.noticeln("[TRANSPORT] UART%d RS485 half-duplex, %u baud, RX %d TX %d DIR %d",
                 static_cast<int>(_uart), static_cast<unsigned>(_baud),
                 _rxPin, _txPin, _dirPin);
}

SerialEvent SerialTransport::waitEvent(uint32_t timeoutMillis) {
    if (_events == nullptr) {
        vTaskDelay(pdMS_TO_TICKS(timeoutMillis));
        return SerialEvent::None;
    }

    uart_event_t event;
    if (xQueueReceive(_events, static_cast<void*>(&event), pdMS_TO_TICKS(timeoutMillis)) != pdTRUE) {
        return SerialEvent::None;
    }

    switch (event.type) {
        case UART_DATA:
            return SerialEvent::Data;
        case UART_FIFO_OVF:
        case UART_BUFFER_FULL:
            return SerialEvent::Overflow;
        default:
            return SerialEvent::None;
    }
}

void SerialTransport::flushInput() noexcept {
    if (!_ready) {
        return;
    }
    uart_flush_input(_uart);
    if (_events != nullptr) {
        xQueueReset(_events);
    }
}
