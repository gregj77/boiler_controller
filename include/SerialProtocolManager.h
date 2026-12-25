#pragma once

#include <Arduino.h>
#include <Preferences.h>
#include <driver/uart.h>

#include "ConsoleProtocol.h"
#include "ModbusDriver.h"
#include "SerialProtocol.h"
#include "SerialTransport.h"
#include "TransportMode.h"

class NetworkConfig;
class ParameterRegistry;
class RuleEngine;
class RegisterImage;
class OtaManager;
class OtaClient;

// ───────────────────────────────────────────────────────────────────────────
//  SerialProtocolManager
//
//  Owns the RS485 transport, the available strategies and the policy deciding
//  which one is live:
//
//    * the FreeRTOS task that waits for UART events and dispatches them,
//    * the transport-mode persistence (NVS namespace "transport"),
//    * applying a strategy's switch request, and
//    * the USB-console escape hatch, polled in *every* mode.
//
//  A switch is applied only between events, never from inside a protocol: by the
//  time the manager reacts, the acknowledgement for whatever triggered it (a
//  Modbus FC 06/16 reply, or the console's `OK`) is already on the wire.
// ───────────────────────────────────────────────────────────────────────────

class SerialProtocolManager final {
    public:
        static constexpr uint8_t RX_PIN = 16;
        static constexpr uint8_t TX_PIN = 17;
        static constexpr uint8_t DIR_PIN = 18;
        static constexpr uart_port_t UART_PORT = UART_NUM_2;
        static constexpr uint32_t BAUD_RATE = 9600;

        // How long the event loop waits before it also polls the USB console.
        static constexpr uint32_t UART_POLL_TIMEOUT_MILLIS = 20;

        SerialProtocolManager(uint8_t slaveId, RuleEngine& ruleEngine,
                              ParameterRegistry& parameterRegistry,
                              RegisterImage& registerImage,
                              NetworkConfig& networkConfig,
                              ConsoleProtocol::NetworkStatusProvider networkStatus,
                              CommsWatchdog& watchdog,
                              OtaManager& ota,
                              OtaClient& otaClient) noexcept;
        ~SerialProtocolManager();

        SerialProtocolManager(const SerialProtocolManager&) = delete;
        SerialProtocolManager(SerialProtocolManager&&) = delete;
        SerialProtocolManager& operator=(const SerialProtocolManager&) = delete;
        SerialProtocolManager& operator=(SerialProtocolManager&&) = delete;

        void begin();

        TransportMode getTransportMode() const noexcept { return _mode; }

    private:
        static constexpr const char* NVS_NAMESPACE = "transport";
        static constexpr const char* NVS_MODE_KEY = "mode";

        void taskLoop();
        void pollEscapeHatch();
        void applySwitchRequests();
        void activate(SerialProtocolId id, bool persist);
        ISerialProtocol* resolve(SerialProtocolId id) noexcept;

        void loadTransportMode();
        void persistTransportMode(TransportMode mode);

        RuleEngine& _ruleEngine;
        ParameterRegistry& _parameterRegistry;
        NetworkConfig& _networkConfig;

        SerialTransport _transport;
        ModbusDriver _modbus;
        TransportMode _mode;
        ConsoleProtocol _console;

        ISerialProtocol* _active;
        Preferences _prefs;
        bool _nvsReady;
};
