#pragma once
#include "RuleEngine.h"
#include "RegisterImage.h"
#include "SerialProtocolManager.h"
#include "BoilerController.h"
#include "TemperatureDisplay.h"
#include "TemperatureSensor.h"
#include "ParameterRegistry.h"
#include "NetworkConfig.h"
#include "NetworkManager.h"
#include "CommsWatchdog.h"
#include "OtaManager.h"
#include "OtaClient.h"
#include "BootValidator.h"
#include "ModbusTcpServer.h"
#include <Arduino.h>
#include <memory>

class Application final {
private:
    ParameterRegistry _parameterRegistry;
    // The shared register image: both transports read it, the sensors/engine write it.
    RegisterImage _registerImage;
    RuleEngine _ruleEngine;

    // WiFi credentials, the WiFi link, and the serial strategy manager (which owns
    // the RS485 UART, both protocols and the transport-mode policy).
    NetworkConfig _networkConfig;
    NetworkManager _networkManager;

    // Restarts the board when no Modbus master has read it for N minutes.
    // Owned here because both the TCP server (heartbeat) and the console
    // (configuration) need it.
    CommsWatchdog _commsWatchdog;

    // Over-the-air firmware update over WiFi; runs its own task and reads the link
    // state directly, so it sits between the network link and the serial manager.
    OtaManager _ota;

    // Pull-style OTA from GoWater (HTTP): asks the agent API, downloads, verifies
    // the SHA-256 and flashes. Its own task, like OtaManager.
    OtaClient _otaClient;

    // Confirms a freshly OTA-flashed image (ESP-IDF app rollback) once it has
    // proven it boots and stays alive; a crashing image is rolled back for us.
    BootValidator _bootValidator;

    SerialProtocolManager _serialManager;

    // Second transport over the *same* register image (spike) — no state duplication.
    ModbusTcpServer _tcpServer;

    BoilerController _boilerController;    
    TemperatureDisplay _topDisplay;
    TemperatureDisplay _bottomDisplay;
    
    TemperatureSensor::Sensors _sensors;

    uint32_t _lastLogLevelCheck = 0;

    // Boiler sensor safety watchdog: when the BoilerControlRule is not running (disabled /
    // cancelled / tripped) nobody else refreshes the MCP41010, whose wiper position lives in
    // a volatile register.  Re-assert the idle setting at least this often, so a supply glitch
    // cannot leave it at mid-scale (~45 °C) and make the boiler fire for no reason.
    static constexpr uint16_t BOILER_CONTROL_RULE_ID = 1 << 6;
    static constexpr float BOILER_IDLE_TEMP = static_cast<float>(InternalCommandID::CMD_BOILER_OFF);
    static constexpr uint32_t BOILER_IDLE_REFRESH_MS = 10000;
    uint32_t _lastBoilerIdleRefresh = 0;

    void applyConfiguredLogLevel();

public:
    explicit Application() noexcept;

    Application(const Application&) = delete;
    Application(Application&&) = delete;
    Application& operator=(const Application&) = delete;
    Application& operator=(Application&&) = delete;

    void setup();
    void processLoop();

private:
    void handleTopTemp(float measuredTemperature);

    void handleBottomTemp(float measuredTemperature);
    
    void handleBoilerStatusChange(float outputTemp, bool relayOn);
};