#include "ModbusTcpServer.h"

#include "ParameterRegistry.h"
#include "RegisterImage.h"
#include "RegisterMap.h"
#include "RuleEngine.h"
#include "RuleSetup.h"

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

ModbusTcpServer::ModbusTcpServer(RegisterImage& registers,
                                 ParameterRegistry& registry,
                                 RuleEngine& engine,
                                 CommsWatchdog& watchdog) noexcept
: _registers(registers)
, _registry(registry)
, _engine(engine)
, _watchdog(watchdog)
, _server(PORT)
, _client()
, _taskStarted(false)
, _listening(false)
, _frame{}
, _frameLength(0)
, _cmdBlock{0, 0, 0} {}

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

    switch (function) {
        case FC_READ_HOLDING_REGISTERS:
        case FC_READ_INPUT_REGISTERS:
            return buildRead(request, response, function);
        case FC_WRITE_SINGLE_REGISTER:
            return buildWriteSingle(request, response);
        case FC_WRITE_MULTIPLE_REGISTERS:
            return buildWriteMultiple(request, response);
        default:
            Log.warningln("[MBTCP] unsupported function 0x%X", function);
            return buildException(request, response, function, EX_ILLEGAL_FUNCTION);
    }
}

size_t ModbusTcpServer::buildRead(const uint8_t* request, uint8_t* response, uint8_t function) {
    const uint16_t start = bigEndian16(request + MBAP_LENGTH + 1);
    const uint16_t quantity = bigEndian16(request + MBAP_LENGTH + 3);

    if (quantity < 1 || quantity > 125) {
        Log.warningln("[MBTCP] illegal quantity %u", quantity);
        return buildException(request, response, function, EX_ILLEGAL_DATA_VALUE);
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
        // The shared image is kept current by the main loop, so no per-request
        // "refresh" hook is needed: FC04 serves the input bank, FC03 the config
        // block (delegated to the registry) plus the synthesised device id.
        const uint16_t value = (function == FC_READ_INPUT_REGISTERS)
                             ? _registers.readInput(address)
                             : _registers.readHolding(address);
        writeBigEndian16(response + MBAP_LENGTH + 2 + static_cast<size_t>(index) * 2, value);
    }

    // MBAP length field counts everything after it: unit id + fc + byte count + data.
    writeBigEndian16(response + 4, static_cast<uint16_t>(3 + quantity * 2));

    // A read was actually served -> the master is alive.
    _watchdog.heartbeat();

    return MBAP_LENGTH + 2 + static_cast<size_t>(quantity) * 2;
}

size_t ModbusTcpServer::buildWriteSingle(const uint8_t* request, uint8_t* response) {
    const uint16_t address = bigEndian16(request + MBAP_LENGTH + 1);
    const uint16_t value   = bigEndian16(request + MBAP_LENGTH + 3);

    if (!applyHoldingWrite(address, value)) {
        Log.warningln("[MBTCP] FC06 illegal data address %u", address);
        return buildException(request, response, FC_WRITE_SINGLE_REGISTER, EX_ILLEGAL_DATA_ADDRESS);
    }

    // FC06 echoes the request back verbatim (MBAP + unit + fc + address + value).
    for (size_t index = 0; index < 12; ++index) {
        response[index] = request[index];
    }
    response[2] = 0;
    response[3] = 0;

    // The command block is complete once the frame has been applied.
    maybeDispatchCommand();

    _watchdog.heartbeat();
    return 12;
}

size_t ModbusTcpServer::buildWriteMultiple(const uint8_t* request, uint8_t* response) {
    const uint16_t start     = bigEndian16(request + MBAP_LENGTH + 1);
    const uint16_t quantity  = bigEndian16(request + MBAP_LENGTH + 3);
    const uint8_t  byteCount = request[MBAP_LENGTH + 5];

    // PDU: fc + addr(2) + qty(2) + byte count(1) + 2*qty data bytes.
    if (quantity < 1 || quantity > 123 || byteCount != quantity * 2) {
        Log.warningln("[MBTCP] FC16 illegal quantity %u / byte count %u", quantity, byteCount);
        return buildException(request, response, FC_WRITE_MULTIPLE_REGISTERS, EX_ILLEGAL_DATA_VALUE);
    }

    // Validate the whole range first, so a partially-invalid frame changes nothing.
    for (uint16_t index = 0; index < quantity; ++index) {
        const uint16_t address = static_cast<uint16_t>(start + index);
        if (!isCommandBlockAddress(address) && !isParameterAddress(address)) {
            Log.warningln("[MBTCP] FC16 illegal data address %u", address);
            return buildException(request, response, FC_WRITE_MULTIPLE_REGISTERS, EX_ILLEGAL_DATA_ADDRESS);
        }
    }

    for (uint16_t index = 0; index < quantity; ++index) {
        const uint16_t value = bigEndian16(request + MBAP_LENGTH + 6 + static_cast<size_t>(index) * 2);
        applyHoldingWrite(static_cast<uint16_t>(start + index), value);
    }

    // FC16 response echoes the header and the write range (MBAP + unit + fc + addr + qty).
    for (size_t index = 0; index < 12; ++index) {
        response[index] = request[index];
    }
    response[2] = 0;
    response[3] = 0;
    // The MBAP length field must describe THIS response - unit + fc + addr + qty = 6 -
    // not the request's PDU, which also carries the byte count and the payload data.
    // Copying the request length made the master wait for bytes that never arrive.
    writeBigEndian16(response + 4, 6);
    response[6] = request[6];
    response[7] = FC_WRITE_MULTIPLE_REGISTERS;

    maybeDispatchCommand();

    _watchdog.heartbeat();
    return 12;
}

// ── holding-register write routing ─────────────────────────────────────────

bool ModbusTcpServer::isCommandBlockAddress(uint16_t address) {
    // The command block is 1000 (id) plus the two adjacent data words (1001, 1002).
    // Take the larger of the two data registers as the block end so the check does
    // not depend on which one is named HIGH and which LOW.
    const uint16_t blockEnd = registermap::CMD_HIGH_REG > registermap::CMD_LOW_REG
                            ? registermap::CMD_HIGH_REG : registermap::CMD_LOW_REG;
    return address >= registermap::CMD_TYPE_REG && address <= blockEnd;
}

bool ModbusTcpServer::isParameterAddress(uint16_t address) const {
    const size_t count = _registry.getParameterCount();
    for (size_t index = 0; index < count; ++index) {
        if (_registry.getParameterAddress(index) == address) {
            return true;
        }
    }
    return false;
}

bool ModbusTcpServer::applyHoldingWrite(uint16_t address, uint16_t value) {
    if (isCommandBlockAddress(address)) {
        _cmdBlock[address - registermap::CMD_TYPE_REG] = value;
        return true;
    }
    if (isParameterAddress(address)) {
        // Delegate to the registry, which validates the range, applies the pair
        // rules and records a NACK in the config-write-status register (25) on
        // rejection — exactly like the RTU path.
        _registry.writeRegister(address, value);
        return true;
    }
    // Device id, the transport selector and anything else are not writable over
    // TCP (the console switch stays an RS485-only concern).
    return false;
}

void ModbusTcpServer::maybeDispatchCommand() {
    if (_cmdBlock[0] == 0) {
        return;
    }

    Command cmd;
    cmd.id = _cmdBlock[0];
    // Assemble the 32-bit command data from the named registers (index = address -
    // CMD_TYPE_REG), so the word order always matches ModbusDriver's RTU decode.
    const uint32_t high = _cmdBlock[registermap::CMD_HIGH_REG - registermap::CMD_TYPE_REG];
    const uint32_t low  = _cmdBlock[registermap::CMD_LOW_REG - registermap::CMD_TYPE_REG];
    cmd.data = static_cast<int32_t>((high << 16) | low);

    // Clear the staging exactly as the RTU driver clears its command registers, so
    // a later partial write cannot re-fire a stale command.
    _cmdBlock[0] = 0;
    _cmdBlock[1] = 0;
    _cmdBlock[2] = 0;

    Log.traceln("[MBTCP] Received command: ID=%d, Data=%d", cmd.id, cmd.data);
    _engine.dispatchHostCommand(cmd);
}
