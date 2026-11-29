#include "MinTemperatureRule.h"
#include "ParameterRegistry.h"
#include "BoilerController.h"
#include "RuleEngine.h"
#include <ArduinoLog.h>

MinTemperatureRule::MinTemperatureRule(const ParameterRegistry& registry) noexcept
: _registry(registry)
, _isActive(false) {
}

void MinTemperatureRule::processCommand(const Command& cmd, ICommandDispatcher& dispatcher) {
    if (cmd.id == CMD_NOTIFY_TEMP_TOP) {
        _currentTemperature = cmd.data / 100.0f;
        const MinTempParams cfg = _registry.getConfig<MinTempParams>(getId());

        if (_isActive) {
            if (_currentTemperature  >= cfg.targetTemp) {
                _isActive = false;
                dispatcher.dispatchCommand({CMD_RELAY_CTRL_OFF, getId()}); 
                Log.infoln("[MIN_TEMP_RULE] Temperature back to normal (%F °C), deactivating rule", _currentTemperature);
            }
        }
        else {
            if (_currentTemperature <= cfg.triggerTemp) {
                _isActive = true;
                dispatcher.dispatchCommand({CMD_RELAY_CTRL_ON, getId()}); 
                Log.infoln("[MIN_TEMP_RULE] Temperature dropped below threshold (%F °C), activating rule", _currentTemperature);
            }
        }
    }
}   

void MinTemperatureRule::onStop(ICommandDispatcher& dispatcher) {
    if (_isActive) {
        _isActive = false;
        dispatcher.dispatchCommand({CMD_RELAY_CTRL_OFF, getId()}); 
        Log.noticeln("[MIN_TEMP_RULE] Rule stopped, ensuring heat pump is turned off");
    }
}