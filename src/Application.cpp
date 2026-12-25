#include "Application.h"
#include "MinTemperatureRule.h"
#include "HighProductionYieldRule.h"
#include "LegionellaRule.h"
#include "BoilerControlRule.h"
#include "HeatPumpControlRule.h"
#include "HotWaterBoostRule.h"
#include "LowTemperatureBoostRule.h"
#include "DebugRule.h"

#include <Arduino.h>
#include <ArduinoLog.h>
#include <memory>

#define SLAVE_ID 77

Application::Application() noexcept: 
        _registerImage(_parameterRegistry, static_cast<uint8_t>(SLAVE_ID)),
        _ruleEngine(_parameterRegistry, _registerImage),
        _networkManager(_networkConfig),
        _ota(),
        _otaClient(_registerImage),
        _serialManager(SLAVE_ID, _ruleEngine, _parameterRegistry, _registerImage, _networkConfig,
                       [this]() { return _networkManager.status(); }, _commsWatchdog, _ota, _otaClient),
        _tcpServer(_registerImage, _parameterRegistry, _ruleEngine, _commsWatchdog),
        _topDisplay(TemperatureDisplay::createTopTemperatureDisplay(_parameterRegistry)),
        _bottomDisplay(TemperatureDisplay::createBottomTemperatureDisplay(_parameterRegistry)),
        _boilerController([this](float temperature, bool relay) { 
            handleBoilerStatusChange(temperature, relay);  
        }),
        _sensors({
            TemperatureSensor::createTopTankSensor(_parameterRegistry, [this](float temp) { 
                handleTopTemp(temp); 
            }), 
            TemperatureSensor::createBottomTankSensor(_parameterRegistry, [this](float temp) { 
                handleBottomTemp(temp); 
            })
        }) {

    _ruleEngine.registerRule(std::unique_ptr<MinTemperatureRule>(new MinTemperatureRule(_parameterRegistry)), true);            
    _ruleEngine.registerRule(std::unique_ptr<HighProductionYieldRule>(new HighProductionYieldRule(_parameterRegistry)), true);
    _ruleEngine.registerRule(std::unique_ptr<HotWaterBoostRule>(new HotWaterBoostRule(_parameterRegistry)), false);
    _ruleEngine.registerRule(std::unique_ptr<LegionellaRule>(new LegionellaRule()), false);
    _ruleEngine.registerRule(std::unique_ptr<LowTemperatureBoostRule>(new LowTemperatureBoostRule(_parameterRegistry)), true);
    _ruleEngine.registerRule(std::unique_ptr<HeatPumpControlRule>(new HeatPumpControlRule(_boilerController)), true);
    _ruleEngine.registerRule(std::unique_ptr<BoilerControlRule>(new BoilerControlRule(_boilerController, _parameterRegistry)), true);
    // Debug override: registered last and OFF by default.  It is brought in alone by
    // CMD_DEBUG_OVERRIDE (the engine disables every other rule first), so it is not
    // part of the compiled default policy (0x0073).
    _ruleEngine.registerRule(std::unique_ptr<DebugRule>(new DebugRule(_boilerController, _parameterRegistry)), false);


    Log.noticeln("[APP] Application instance created");
}

void Application::setup() {
        Log.noticeln("[APP] Starting sensor setup....");
        _parameterRegistry.begin();
        _bootValidator.begin();
        _networkConfig.begin();
        _commsWatchdog.begin();
        _networkManager.begin();
        _ota.begin();
        _otaClient.begin();
        applyConfiguredLogLevel();
        _serialManager.begin();
        _tcpServer.begin();
        _sensors.setup();
        _ruleEngine.init();
        _boilerController.toggleHeatPump(false);
        _boilerController.setOutputTemperature(90.0f);
        Log.noticeln("[APP] Setup complete");
}    


void Application::handleBoilerStatusChange(float outputTemp, bool relayOn) {
    // The controller already logs the output temperature; the register image only
    // needs the relay state.
    (void)outputTemp;
    _registerImage.setBoilerRelay(relayOn);
}

void Application::handleTopTemp(float measuredTemperature) {
    if (isnan(measuredTemperature)) {
        Log.warningln("[APP] Received NaN temperature reading for top sensor");
        _topDisplay.onMeasureError();
        _registerImage.setTopTemperature(0, TempReading::Error);
        _ruleEngine.dispatchCommand({CMD_TOP_SENSOR_ERROR, 0});
        return;
    } else {
        auto reading = _topDisplay.onNewTemperatureReading(measuredTemperature);
        _registerImage.setTopTemperature(measuredTemperature, reading);
        _ruleEngine.dispatchCommand({CMD_NOTIFY_TEMP_TOP, static_cast<int32_t>(measuredTemperature * 100)});
    }
}

void Application::handleBottomTemp(float measuredTemperature) {
    if (isnan(measuredTemperature)) {
        Log.warningln("[APP] Received NaN temperature reading for bottom sensor");
        _bottomDisplay.onMeasureError();
        _registerImage.setBottomTemperature(0, TempReading::Error);
        _ruleEngine.dispatchCommand({CMD_BOTTOM_SENSOR_ERROR, 0});
        return;
    } else {
        auto reading = _bottomDisplay.onNewTemperatureReading(measuredTemperature);
        _registerImage.setBottomTemperature(measuredTemperature, reading);
        _ruleEngine.dispatchCommand({CMD_NOTIFY_TEMP_BOTTOM, static_cast<int32_t>(measuredTemperature * 100)});
    }
}

void Application::applyConfiguredLogLevel() {
    // The ArduinoLog level lives in the system config block (register 334), so the console
    // verbosity is a runtime setting rather than a compiled-in constant.
    const SystemParams cfg = _parameterRegistry.getConfig<SystemParams>(ParameterBit::SYSTEM_RULE_ID);
    const int level = static_cast<int>(cfg.logLevel);

    if (Log.getLevel() != level) {
        // Announce *before* switching, so the message is visible at the old level too.
        Log.noticeln("[APP] Log level changed to %d (register 334)", level);
        Log.setLevel(level);
    }
}

void Application::processLoop() {
    
    uint16_t currentMask = _ruleEngine.getRunningRulesMask();
    _ruleEngine.processCommands();
    uint16_t updatedMask = _ruleEngine.getRunningRulesMask();

    if (currentMask != updatedMask) {
        Log.noticeln("[APP] Active rules mask changed");
        _sensors.requireSensorUpdate();
    }

    // Publish the derived block (rule masks/states, override masks) so both transports
    // read current values: telemetry regs 0..5 are written by the sensor/boiler
    // callbacks above and by the engine when it consumes CMD_BOILER_*.
    _registerImage.refreshDerived(_ruleEngine);

    const uint32_t now = millis();

    // Boiler sensor safety watchdog: the BoilerControlRule drives the MCP41010 while it runs,
    // but when it is disabled / cancelled / tripped nobody refreshes the wiper.  The MCP41010
    // stores its position in a volatile register, so a supply glitch could leave it at
    // mid-scale (~45 °C) — which the boiler reads as a demand and fires on.  Re-assert the idle
    // setting periodically to bound that risk.
    if ((_ruleEngine.getRunningRulesMask() & BOILER_CONTROL_RULE_ID) == 0
        && (now - _lastBoilerIdleRefresh) >= BOILER_IDLE_REFRESH_MS) {
        _lastBoilerIdleRefresh = now;
        _boilerController.setOutputTemperature(BOILER_IDLE_TEMP);
    }

    // The log level is a config parameter (register 334): re-read it once a second so a
    // write from the master takes effect without a reboot.
    if (now - _lastLogLevelCheck >= 1000) {
        _lastLogLevelCheck = now;
        applyConfiguredLogLevel();
        // The WiFi watchdog rides the same 1 Hz tick: reconnect attempts and config
        // changes from the console are handled here.
        _networkManager.loop();
        // Same tick: restart if no Modbus master has read us for the configured time.
        _commsWatchdog.loop();
        // And confirm a freshly OTA-flashed image once it has survived the health window.
        _bootValidator.loop();
    }
}