#include "SerialProtocolManager.h"

#include "NetworkConfig.h"

#include <ArduinoLog.h>

SerialProtocolManager::SerialProtocolManager(uint8_t slaveId, RuleEngine& ruleEngine,
                                             ParameterRegistry& parameterRegistry,
                                             RegisterImage& registerImage,
                                             NetworkConfig& networkConfig,
                                             ConsoleProtocol::NetworkStatusProvider networkStatus,
                                             CommsWatchdog& watchdog,
                                             OtaManager& ota,
                                             OtaClient& otaClient) noexcept
: _ruleEngine(ruleEngine)
, _parameterRegistry(parameterRegistry)
, _networkConfig(networkConfig)
, _transport(Serial2, UART_PORT, RX_PIN, TX_PIN, DIR_PIN, BAUD_RATE)
, _modbus(_transport.port(), slaveId, ruleEngine, parameterRegistry, registerImage)
, _mode(TransportMode::Modbus)
, _console(networkConfig, [this]() { return _mode; }, std::move(networkStatus), watchdog, ota, otaClient)
, _active(&_modbus)
, _nvsReady(false) {}

SerialProtocolManager::~SerialProtocolManager() {
    if (_nvsReady) {
        _prefs.end();
    }
}

ISerialProtocol* SerialProtocolManager::resolve(SerialProtocolId id) noexcept {
    return (id == SerialProtocolId::Console) ? static_cast<ISerialProtocol*>(&_console)
                                             : static_cast<ISerialProtocol*>(&_modbus);
}

void SerialProtocolManager::begin() {
    _transport.begin();
    _modbus.begin(BAUD_RATE);
    _console.begin();

    loadTransportMode();
    activate(protocolForMode(_mode), false);

    Log.noticeln("[SERIAL] Transport mode: %s (register %d, persisted=%s)",
                 transportModeName(_mode), ModbusDriver::TRANSPORT_MODE_REG, _nvsReady ? "yes" : "no");

    xTaskCreate([](void* ptr) {
        static_cast<SerialProtocolManager*>(ptr)->taskLoop();
    }, "SerialTask", 6144, this, 10, nullptr);

    // The stack is deliberately larger than the old Modbus task's: `WIFI SET` performs
    // an NVS write (Preferences::putString) from this task, and NVS needs headroom.
}

void SerialProtocolManager::activate(SerialProtocolId id, bool persist) {
    if (id == SerialProtocolId::None) {
        return;
    }

    ISerialProtocol* next = resolve(id);
    if (next == _active) {
        // Already live — only make sure register 300 tells the truth.
        _mode = modeForProtocol(id);
        _modbus.setTransportMode(_mode);
        return;
    }

    _active->onDeactivate();

    // Drop whatever is still in the RX buffer: it belongs to the parser being
    // switched out and would otherwise be fed to the incoming one.
    _transport.flushInput();

    _active = next;
    _mode = modeForProtocol(id);
    _modbus.setTransportMode(_mode);
    _active->onActivate();

    Log.noticeln("[SERIAL] Transport mode -> %s", transportModeName(_mode));

    if (persist) {
        persistTransportMode(_mode);
    }
}

void SerialProtocolManager::taskLoop() {
    while (true) {
        const SerialEvent event = _transport.waitEvent(UART_POLL_TIMEOUT_MILLIS);

        if (event == SerialEvent::Data) {
            HardwareSerial& port = _transport.port();
            _active->onSerialData(port, port);
        } else if (event == SerialEvent::Overflow) {
            _transport.flushInput();
        }

        // The USB console answers in *every* transport mode: that is the escape
        // hatch back to Modbus, and it is also what lets WiFi credentials be
        // provisioned over USB while the RS485 port keeps speaking Modbus.
        pollEscapeHatch();

        // A switch is applied only here — the acknowledgement for whatever triggered
        // it is already on the wire by now.
        applySwitchRequests();
    }
}

void SerialProtocolManager::pollEscapeHatch() {
    // Only touch the console when UART0 actually has bytes: in the steady state the
    // RS485 console may hold a half-typed line that must not be disturbed.
    if (Serial.available() > 0) {
        _console.onSerialData(Serial, Serial);
    }
}

void SerialProtocolManager::applySwitchRequests() {
    SerialProtocolId request = _active->pendingSwitch();
    if (request == SerialProtocolId::None) {
        request = _console.pendingSwitch();
    }
    if (request == SerialProtocolId::None) {
        request = _modbus.pendingSwitch();
    }

    if (request != SerialProtocolId::None) {
        activate(request, true);
    }
}

void SerialProtocolManager::loadTransportMode() {
    uint16_t stored = ModbusDriver::TRANSPORT_MODE_MODBUS;

    if (_prefs.begin(NVS_NAMESPACE, false)) {
        _nvsReady = true;
        stored = _prefs.getUShort(NVS_MODE_KEY, ModbusDriver::TRANSPORT_MODE_MODBUS);
    } else {
        Log.errorln("[SERIAL] Cannot open NVS namespace '%s' - transport mode defaults to Modbus",
                    NVS_NAMESPACE);
    }

    // Anything but the explicit "serial" marker means Modbus: an unknown value must
    // never leave the device silent on a bus it is supposed to serve.
    _mode = (stored == ModbusDriver::TRANSPORT_MODE_SERIAL) ? TransportMode::Serial
                                                            : TransportMode::Modbus;
}

void SerialProtocolManager::persistTransportMode(TransportMode mode) {
    if (!_nvsReady) {
        Log.warningln("[SERIAL] NVS unavailable - transport mode not persisted");
        return;
    }

    const uint16_t value = (mode == TransportMode::Serial) ? ModbusDriver::TRANSPORT_MODE_SERIAL
                                                           : ModbusDriver::TRANSPORT_MODE_MODBUS;
    _prefs.putUShort(NVS_MODE_KEY, value);
    Log.noticeln("[SERIAL] Transport mode %s persisted", transportModeName(mode));
}
