#include "ModbusTcpServer.h"

#include "ModbusDriver.h"

#include <ArduinoLog.h>

#include <cstring>

namespace {
    inline uint16_t bigEndian16(const uint8_t* bytes) {
        return static_cast<uint16_t>((static_cast<uint16_t>(bytes[0]) << 8) | bytes[1]);
    }

    inline void writeBigEndian16(uint8_t* bytes, uint16_t value) {
        bytes[0] = static_cast<uint8_t>(value >> 8);
        bytes[1] = static_cast<uint8_t>(value & 0xFF);
    }
}

ModbusTcpServer::ModbusTcpServer(ModbusDriver& registers, CommsWatchdog& watchdog) noexcept
: _registers(registers)
, _watchdog(watchdog)
, _server(PORT)
, _client()
, _taskStarted(false)
, _listening(false)
, _frame{}
, _frameLength(0) {}

ModbusTcpServer::~ModbusTcpServer() {
    stopListening();
}

bool ModbusTcpServer::begin() {
    if (_taskStarted) {
        return true;
    }
    _taskStarted = true;

    const BaseType_t created = xTaskCreatePinnedToCore([](void* ptr) {
        static_cast<ModbusTcpServer*>(ptr)->taskLoop();
    }, "ModbusTcpTask", 4096, this, 5, nullptr, 0);

    if (created != pdPASS) {
        _taskStarted = false;
        Log.errorln("[MBTCP] Cannot create the Modbus TCP task");
        return false;
    }

    Log.noticeln("[MBTCP] Modbus TCP server task started (port %u, waits for WiFi)", PORT);
    return true;
}

void ModbusTcpServer::taskLoop() {
    while (true) {
        if (WiFi.status() != WL_CONNECTED) {
            if (_listening) {
                stopListening();
            }
            vTaskDelay(pdMS_TO_TICKS(500));
            continue;
        }

        if (!_listening) {
            startListening();
        }

        serveOnce();
        vTaskDelay(pdMS_TO_TICKS(2));
    }
}

void ModbusTcpServer::startListening() {
    _server.begin(PORT);
    _server.setNoDelay(true);
    _listening = true;

    Log.noticeln("[MBTCP] Modbus TCP server listening on %s:%u (unit id from the request is echoed)",
                 WiFi.localIP().toString().c_str(), PORT);
}

void ModbusTcpServer::stopListening() {
    closeClient();
    _server.end();
    _listening = false;
    Log.warningln("[MBTCP] WiFi down - Modbus TCP server stopped");
}

void ModbusTcpServer::closeClient() {
    if (_client) {
        _client.stop();
    }
    _frameLength = 0;
}

void ModbusTcpServer::serveOnce() {
    if (!_client || !_client.connected()) {
        if (_client) {
            Log.noticeln("[MBTCP] client disconnected");
            closeClient();
        }

        WiFiClient candidate = _server.available();
        if (!candidate) {
            return;
        }
        _client = candidate;
        _frameLength = 0;
        Log.noticeln("[MBTCP] client connected from %s", _client.remoteIP().toString().c_str());
    }

    drainIntoBuffer();
    processBufferedFrames();
}

void ModbusTcpServer::drainIntoBuffer() {
    while (_client.available() > 0 && _frameLength < FRAME_CAPACITY) {
        const int raw = _client.read();
        if (raw < 0) {
            break;
        }
        _frame[_frameLength++] = static_cast<uint8_t>(raw);
    }
}

void ModbusTcpServer::processBufferedFrames() {
    while (_frameLength >= MBAP_LENGTH) {
        const uint16_t declared = bigEndian16(_frame + 4);   // bytes after the length field
        const size_t frameLength = 6 + declared;

        if (declared < 2 || frameLength > FRAME_CAPACITY) {
            Log.warningln("[MBTCP] bad MBAP length %u - dropping the client", declared);
            closeClient();
            return;
        }
        if (_frameLength < frameLength) {
            return;                       // the rest of the frame has not arrived yet
        }

        uint8_t response[FRAME_CAPACITY];
        const size_t responseLength = buildFrame(_frame, response);
        if (responseLength == 0) {
            closeClient();
            return;
        }
        _client.write(response, responseLength);

        const size_t remaining = _frameLength - frameLength;
        if (remaining > 0) {
            memmove(_frame, _frame + frameLength, remaining);
        }
        _frameLength = remaining;
    }
}

size_t ModbusTcpServer::buildException(const uint8_t* request, uint8_t* response,
                                       uint8_t function, uint8_t code) {
    response[0] = request[0];                       // transaction id (high)
    response[1] = request[1];                       // transaction id (low)
    response[2] = 0;                                // protocol id = 0
    response[3] = 0;
    response[4] = 0;                                // length = unit id + fc + exception code
    response[5] = 3;
    response[6] = request[6];                       // unit id is echoed, whatever it was
    response[MBAP_LENGTH] = static_cast<uint8_t>(function | 0x80);
    response[MBAP_LENGTH + 1] = code;
    return MBAP_LENGTH + 2;
}

size_t ModbusTcpServer::buildFrame(const uint8_t* request, uint8_t* response) {
    const uint8_t function = request[MBAP_LENGTH];

    if (function != FC_READ_HOLDING_REGISTERS && function != FC_READ_INPUT_REGISTERS) {
        Log.warningln("[MBTCP] unsupported function 0x%X", function);
        return buildException(request, response, function, EX_ILLEGAL_FUNCTION);
    }

    const uint16_t start = bigEndian16(request + MBAP_LENGTH + 1);
    const uint16_t quantity = bigEndian16(request + MBAP_LENGTH + 3);

    if (quantity < 1 || quantity > 125) {
        Log.warningln("[MBTCP] illegal quantity %u", quantity);
        return buildException(request, response, function, EX_ILLEGAL_DATA_VALUE);
    }

    // The derived part of the input bank is otherwise only published when an RTU
    // frame arrives, so a TCP-only client would read stale masks.
    if (function == FC_READ_INPUT_REGISTERS) {
        _registers.refreshInputRegisters();
    }

    response[0] = request[0];
    response[1] = request[1];
    response[2] = 0;
    response[3] = 0;
    response[6] = request[6];
    response[MBAP_LENGTH] = function;
    response[MBAP_LENGTH + 1] = static_cast<uint8_t>(quantity * 2);

    for (uint16_t index = 0; index < quantity; ++index) {
        const uint16_t address = static_cast<uint16_t>(start + index);
        const uint16_t value = (function == FC_READ_INPUT_REGISTERS)
                             ? _registers.readInputRegister(address)
                             : _registers.readHoldingRegister(address);
        writeBigEndian16(response + MBAP_LENGTH + 2 + static_cast<size_t>(index) * 2, value);
    }

    // MBAP length field counts everything after it: unit id + fc + byte count + data.
    writeBigEndian16(response + 4, static_cast<uint16_t>(3 + quantity * 2));

    // A read was actually served -> the master is alive.
    _watchdog.heartbeat();

    return MBAP_LENGTH + 2 + static_cast<size_t>(quantity) * 2;
}
