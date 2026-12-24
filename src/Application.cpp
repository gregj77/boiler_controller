#include "Application.h"
#include "MinTemperatureRule.h"
#include "HighProductionYieldRule.h"
#include "LegionellaRule.h"
#include "BoilerControlRule.h"
#include "HeatPumpControlRule.h"
#include "HotWaterBoostRule.h"
#include "LowTemperatureBoostRule.h"

#include <Arduino.h>
#include <ArduinoLog.h>
#include <memory>

#define SLAVE_ID 77

Application::Application() noexcept: 
        _ruleEngine(_parameterRegistry),
        _commDriver(SLAVE_ID, _ruleEngine, _parameterRegistry),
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


    Log.noticeln("[APP] Application instance created");
}

void Application::setup() {
        Log.noticeln("[APP] Starting sensor setup....");
        _parameterRegistry.begin();
        applyConfiguredLogLevel();
        _commDriver.initializeTaskLoop();
        _sensors.setup();
        _ruleEngine.init();
        _boilerController.toggleHeatPump(false);
        _boilerController.setOutputTemperature(90.0f);
        Log.noticeln("[APP] Setup complete");
}    


void Application::handleBoilerStatusChange(float outputTemp, bool relayOn) {
    _commDriver.onBoilerStatusChanged(outputTemp, relayOn);
}

void Application::handleTopTemp(float measuredTemperature) {
    if (isnan(measuredTemperature)) {
        Log.warningln("[APP] Received NaN temperature reading for top sensor");
        _topDisplay.onMeasureError();
        _commDriver.onNewTankTopTemperature(0, TempReading::Error);
        _ruleEngine.dispatchCommand({CMD_TOP_SENSOR_ERROR, 0});
        return;
    } else {
        auto reading = _topDisplay.onNewTemperatureReading(measuredTemperature);
        _commDriver.onNewTankTopTemperature(measuredTemperature, reading);
        _ruleEngine.dispatchCommand({CMD_NOTIFY_TEMP_TOP, static_cast<int32_t>(measuredTemperature * 100)});
    }
}

void Application::handleBottomTemp(float measuredTemperature) {
    if (isnan(measuredTemperature)) {
        Log.warningln("[APP] Received NaN temperature reading for bottom sensor");
        _bottomDisplay.onMeasureError();
        _commDriver.onNewTankBottomTemperature(0, TempReading::Error);
        _ruleEngine.dispatchCommand({CMD_BOTTOM_SENSOR_ERROR, 0});
        return;
    } else {
        auto reading = _bottomDisplay.onNewTemperatureReading(measuredTemperature);
        _commDriver.onNewTankBottomTemperature(measuredTemperature, reading);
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

    _commDriver.onObservabilityData(_ruleEngine.getHeatingProgress(), _ruleEngine.getHeatPumpRequests());
    _commDriver.onBoilerTemperatures(_ruleEngine.getBoilerSetpoint(), _ruleEngine.getBoilerOutputTemp());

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
    }
}