#include <Arduino.h>
#include <ArduinoLog.h>
#include <algorithm>
#include "BoilerControlRule.h"
#include "BoilerController.h"
#include "ParameterRegistry.h"
#include "ICommandDispatcher.h"
#include "RuleSetup.h"
#include "Utils.h"

BoilerControlRule::BoilerControlRule(BoilerController& boilerController, const ParameterRegistry& registry) noexcept
: _boilerController(boilerController)
, _registry(registry)
, _stopProgressCode(0)
, _hasSensorData(false)
, _lastMcpWrite(0) { 
    _activeRequests.reserve(8);
}

void BoilerControlRule::onInit(ICommandDispatcher& dispatcher) {
    _boilerController.setOutputTemperature(IDLE_TEMP);    
    dispatcher.registerTimer(*this, 1000, true);

    _targetTemperature = IDLE_TEMP;
    _currentOutputTemperature = IDLE_TEMP;
    _lastMeasuredTemp = 0.0f;
    _tempAtStartOfHeating = 0.0f;
    _lastSensorUpdate = 0;
    _heatingStartTime = 0;
    _stopProgressCode = 0;
    _hasSensorData = false;
    _lastMcpWrite = 0;

    Log.noticeln("[BOILER_CTRL_RULE] Initialized, boiler set to idle temperature of %F °C", IDLE_TEMP);
}

void BoilerControlRule::processCommand(const Command& cmd, ICommandDispatcher& dispatcher) {
    
    if (cmd.id == CMD_BOTTOM_SENSOR_ERROR || cmd.id == CMD_TOP_SENSOR_ERROR) {
        Log.warningln("[BOILER_CTRL_RULE] Received sensor error notification, stopping boiler control rule to prevent damage");
        _stopProgressCode = -1;         // safety stop -> 0xFFFF in the progress register
        dispatcher.stopRule(*this, StopReason::Tripped);
        return;
    }

    if (cmd.id == CMD_NOTIFY_TEMP_TOP) {
        _lastMeasuredTemp = cmd.data / 100.0f;
        _lastSensorUpdate = millis();
        _hasSensorData = true;
        return;
    }

    if (cmd.id >= CMD_BOILER_25_DEGREES && cmd.id <= CMD_BOILER_OFF) {
        uint16_t ruleId = static_cast<uint16_t>(cmd.data);
        auto it = std::find(_activeRequests.begin(), _activeRequests.end(), ruleId);

        if (cmd.id == CMD_BOILER_OFF) {
            if (it != _activeRequests.end()) {
                _activeRequests.erase(it);
                Log.infoln("[BOILER_CTRL_RULE] Received boiler off command from rule %d, removing request", ruleId);
            }
        } else {
            uint8_t requestedTemp = static_cast<uint8_t>(cmd.id);
            if (it != _activeRequests.end()) {
                it->temperature = requestedTemp;
            } else {
                _activeRequests.push_back({ruleId, requestedTemp});
            }
            Log.noticeln("[BOILER_CTRL_RULE] Received boiler temperature request of %d °C from rule %d", requestedTemp, ruleId);
        }
        calculateTarget();
    }    
}

void BoilerControlRule::onTimer(ICommandDispatcher& dispatcher) {
    uint32_t now = millis();
    const BoilerControlParams cfg = _registry.getConfig<BoilerControlParams>(getId());
    const uint32_t sensorTimeoutMs     = static_cast<uint32_t>(cfg.sensorTimeout) * 60UL * 1000UL;
    const uint32_t efficiencyTimeoutMs = static_cast<uint32_t>(cfg.efficiencyTimeout) * 60UL * 1000UL;

    // While at least one rule requests boiler heat, feed the boiler an emulated
    // sensor value `heatOffset` °C colder than the real top-probe reading, so the
    // boiler always sees a deficit and keeps firing (it modulates with the tank
    // temperature). With no active request the boiler is driven to idle (off).
    // Emulate only once a real top-probe reading exists: before the first CMD_NOTIFY_TEMP_TOP the
    // stored temperature is still 0 °C, so `0 °C − heat offset` would ask the boiler for maximum
    // heat (pot step 0) for the first seconds after a boot or a re-trigger.  Hold the idle
    // sentinel instead, which the boiler reads as "already hot, no demand".
    const float heatOffset = static_cast<float>(cfg.heatOffset);
    // Per-installation calibration: the boiler's own ADC reads the emulated NTC a little
    // low (MCP41010 wiper + part tolerance), so a positive offset nudges the value we feed
    // it back up.  Applied only to the demand path — the idle sentinel stays the off value.
    const float tempOffset = static_cast<float>(cfg.tempCalibrationC);
    const float emulatedOutputTemp = (hasHeatDemand() && _hasSensorData)
                                   ? (_lastMeasuredTemp - heatOffset + tempOffset)
                                   : IDLE_TEMP;

    const bool valueChanged = std::abs(emulatedOutputTemp - _currentOutputTemperature) > 0.05f;
    // Periodic unconditional rewrite, so a wiper glitch cannot survive while the emulated
    // temperature happens to be constant (see MCP_REFRESH_INTERVAL_MS).
    const bool refreshDue = (now - _lastMcpWrite) >= MCP_REFRESH_INTERVAL_MS;

    if (valueChanged || refreshDue) {
        _currentOutputTemperature = emulatedOutputTemp;
        _boilerController.setOutputTemperature(_currentOutputTemperature);
        _lastMcpWrite = now;
    }

    int progress = utils::calculateProgress(_lastMeasuredTemp, _targetTemperature, _tempAtStartOfHeating);

    if (_targetTemperature < IDLE_TEMP) { 
        // No sensor data: stop for safety instead of silently going quiet — the rule state must
        // show the fault (latched `Tripped`) so a supervisor sees why the boiler went idle.
        if (now - _lastSensorUpdate > sensorTimeoutMs) {
            _stopProgressCode = -1;
            dispatcher.stopRule(*this, StopReason::Tripped);    // onStop() publishes the idle snapshot
            return;
        } 
         // no heating progress (temperature not rising)
        if (now - _heatingStartTime > efficiencyTimeoutMs
            && (_lastMeasuredTemp - _tempAtStartOfHeating) < 1.5f) {
            _stopProgressCode = -2;
            dispatcher.stopRule(*this, StopReason::Tripped);
            return;
        }
    }    

    // Expose the aggregated setpoint and the emulated output temperature fed to the
    // boiler (both rounded to whole °C) so the Modbus status can report them.
    const int32_t setpointC = (_targetTemperature > 0.0f)
                            ? static_cast<int32_t>(_targetTemperature + 0.5f) : 0;
    const int32_t outputC   = (_currentOutputTemperature > 0.0f)
                            ? static_cast<int32_t>(_currentOutputTemperature + 0.5f) : 0;
    dispatcher.dispatchCommand({CMD_BOILER_SETPOINT, setpointC});
    dispatcher.dispatchCommand({CMD_BOILER_OUTPUT, outputC});
    dispatcher.dispatchCommand({CMD_BOILER_PROGRESS, progress});
}

void BoilerControlRule::onStop(ICommandDispatcher& dispatcher) {
    stop(dispatcher, "Rule stopped");
}

void BoilerControlRule::calculateTarget() {
    float oldTarget = _targetTemperature;

    if (_activeRequests.empty()) {
        _targetTemperature = IDLE_TEMP;
    } else {
        // Aggregate to the *hottest* demand. Every colder requester is satisfied
        // on the way up, so the boiler heats until the highest requested
        // temperature is reached; each rule releases its own request when done.
        const auto hottest = std::max_element(
            _activeRequests.begin(), _activeRequests.end(),
            [](const BoilerTempRequest& a, const BoilerTempRequest& b) {
                return a.temperature < b.temperature;
            });
        _targetTemperature = static_cast<float>(hottest->temperature);
    }

    if (oldTarget >= IDLE_TEMP - 0.1f && _targetTemperature < IDLE_TEMP) {
        _heatingStartTime = millis();
        _tempAtStartOfHeating = _lastMeasuredTemp;
        Log.noticeln("[BOILER_CTRL_RULE] Heating cycle started. Target: %F °C", _targetTemperature);
    }    
}

void BoilerControlRule::stop(ICommandDispatcher& dispatcher, const char* reason) {
    Log.noticeln("[BOILER_CTRL_RULE] boiler control rule stop: %s", reason);
    _activeRequests.clear();
    _targetTemperature = IDLE_TEMP;
    _currentOutputTemperature = IDLE_TEMP;
    _lastMeasuredTemp = 0.0f;
    _tempAtStartOfHeating = 0.0f;
    _boilerController.setOutputTemperature(IDLE_TEMP);

    // Publish the idle snapshot, so the status registers cannot keep values from a cycle that is
    // already over: with no demand both the setpoint and the temperature given to the boiler read
    // the 90 °C off sentinel, and progress becomes 0 (0xFFFF after a safety stop).
    dispatcher.dispatchCommand({CMD_BOILER_SETPOINT, static_cast<int32_t>(IDLE_TEMP)});
    dispatcher.dispatchCommand({CMD_BOILER_OUTPUT, static_cast<int32_t>(IDLE_TEMP)});
    dispatcher.dispatchCommand({CMD_BOILER_PROGRESS, _stopProgressCode});
    _stopProgressCode = 0;
}
