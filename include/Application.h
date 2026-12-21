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

    SerialProtocolManager _serialManager;

    // Second transport over the *same* register image (spike) — no state duplication.
    ModbusTcpServer _tcpServer;

    BoilerController _boilerController;    
    TemperatureDisplay _topDisplay;
    TemperatureDisplay _bottomDisplay;
    
    TemperatureSensor::Sensors _sensors;

    uint32_t _lastLogLevelCheck = 0;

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