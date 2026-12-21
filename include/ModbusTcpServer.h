#pragma once

#include <Arduino.h>
#include <WiFi.h>

#include "CommsWatchdog.h"

class RegisterImage;

// ───────────────────────────────────────────────────────────────────────────
//  ModbusTcpServer                      *** SPIKE ***
//
//  Minimal Modbus TCP (port 502) server that serves the *same* register image
//  the RTU driver already holds: it reads through ModbusDriver instead of
//  keeping a bank of its own, so there is nothing to keep in sync.
//
//  Implemented here: FC 03 (read holding) and FC 04 (read input) — everything
//  the adapter needs for WATER_TANK_STATUS, the *_CFG groups and RULE_STATE.
//  Writes (FC 06 / FC 16) and the remaining codes are deliberately left out;
//  they are the follow-up once the transport itself is proven.
//
//  It runs in its own FreeRTOS task: the main loop blocks up to a second in the
//  rule-engine queue, which is far too slow to answer a TCP client.  The task
//  also waits for the WiFi link before binding the port, and re-binds if the
//  link is lost and comes back.
// ───────────────────────────────────────────────────────────────────────────

class ModbusTcpServer final {
    public:
        static constexpr uint16_t PORT = 502;

        explicit ModbusTcpServer(RegisterImage& registers, CommsWatchdog& watchdog) noexcept;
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
        static size_t buildException(const uint8_t* request, uint8_t* response,
                                     uint8_t function, uint8_t code);

        RegisterImage& _registers;
        CommsWatchdog& _watchdog;
        WiFiServer _server;
        WiFiClient _client;
        bool _taskStarted;
        bool _listening;
        uint8_t _frame[FRAME_CAPACITY];
        size_t _frameLength;
};
