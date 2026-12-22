#pragma once

#include <Arduino.h>
#include <WiFi.h>

#include "CommsWatchdog.h"

class RegisterImage;
class ParameterRegistry;
class RuleEngine;

// ───────────────────────────────────────────────────────────────────────────
//  ModbusTcpServer
//
//  Modbus TCP (port 502) server that serves the *same* register image the RTU
//  driver already holds: it reads through RegisterImage instead of keeping a
//  bank of its own, so there is nothing to keep in sync.
//
//  Implemented here: FC 03 (read holding), FC 04 (read input), FC 06 (write
//  single) and FC 16 (write multiple) — everything the adapter needs for
//  WATER_TANK_STATUS, the *_CFG groups, RULE_STATE and the commands.
//
//  Writes mirror the RTU driver's policy: configuration registers (200+) are
//  delegated to ParameterRegistry (which validates and records a NACK in the
//  config-write-status register), and holding 1000..1002 is the command block
//  staged here and dispatched to the RuleEngine exactly as ModbusDriver does.
//  Everything else (device id, the transport selector) is not writable over
//  TCP, so a master cannot switch the RS485 port through this transport.
//
//  It runs in its own FreeRTOS task: the main loop blocks up to a second in the
//  rule-engine queue, which is far too slow to answer a TCP client.  The task
//  also waits for the WiFi link before binding the port, and re-binds if the
//  link is lost and comes back.
// ───────────────────────────────────────────────────────────────────────────

class ModbusTcpServer final {
    public:
        static constexpr uint16_t PORT = 502;

        explicit ModbusTcpServer(RegisterImage& registers,
                                 ParameterRegistry& registry,
                                 RuleEngine& engine,
                                 CommsWatchdog& watchdog) noexcept;
        ~ModbusTcpServer();

        ModbusTcpServer(const ModbusTcpServer&) = delete;
        ModbusTcpServer(ModbusTcpServer&&) = delete;
        ModbusTcpServer& operator=(const ModbusTcpServer&) = delete;
        ModbusTcpServer& operator=(ModbusTcpServer&&) = delete;

        // Create the serving task.  Returns immediately; binding happens once the
        // WiFi link is up.
        bool begin();

        bool isListening() const noexcept { return _listening; }

    private:
        static constexpr size_t MBAP_LENGTH = 7;
        static constexpr size_t MAX_PDU_LENGTH = 253;
        static constexpr size_t FRAME_CAPACITY = MBAP_LENGTH + MAX_PDU_LENGTH;

        static constexpr uint8_t FC_READ_HOLDING_REGISTERS = 0x03;
        static constexpr uint8_t FC_READ_INPUT_REGISTERS = 0x04;
        static constexpr uint8_t FC_WRITE_SINGLE_REGISTER = 0x06;
        static constexpr uint8_t FC_WRITE_MULTIPLE_REGISTERS = 0x10;

        static constexpr uint8_t EX_ILLEGAL_FUNCTION = 0x01;
        static constexpr uint8_t EX_ILLEGAL_DATA_ADDRESS = 0x02;
        static constexpr uint8_t EX_ILLEGAL_DATA_VALUE = 0x03;

        void taskLoop();
        void serveOnce();
        void startListening();
        void stopListening();
        void closeClient();
        void drainIntoBuffer();
        void processBufferedFrames();

        // Build the whole response frame (MBAP + PDU) for `request`.
        // Returns the byte count, or 0 when the frame is unusable and the client
        // should be dropped.
        size_t buildFrame(const uint8_t* request, uint8_t* response);
        size_t buildRead(const uint8_t* request, uint8_t* response, uint8_t function);
        size_t buildWriteSingle(const uint8_t* request, uint8_t* response);
        size_t buildWriteMultiple(const uint8_t* request, uint8_t* response);
        static size_t buildException(const uint8_t* request, uint8_t* response,
                                     uint8_t function, uint8_t code);

        // Holding-register write routing (mirrors ModbusDriver's policy).
        bool isParameterAddress(uint16_t address) const;
        static bool isCommandBlockAddress(uint16_t address);
        bool applyHoldingWrite(uint16_t address, uint16_t value);
        void maybeDispatchCommand();

        RegisterImage& _registers;
        ParameterRegistry& _registry;
        RuleEngine& _engine;
        CommsWatchdog& _watchdog;
        WiFiServer _server;
        WiFiClient _client;
        bool _taskStarted;
        bool _listening;
        uint8_t _frame[FRAME_CAPACITY];
        size_t _frameLength;

        // Staging for the command block (holding 1000..1002), mirroring the RTU
        // bank: a write fills it, then maybeDispatchCommand() hands it to the
        // engine and clears it.  Touched only by the serving task.
        uint16_t _cmdBlock[3];
};
