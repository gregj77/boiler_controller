#include <Arduino.h>
#include <ArduinoLog.h>
#include "RuleEngine.h"
#include "ParameterRegistry.h"
#include "HighProductionYieldRule.h"


HighProductionYieldRule::HighProductionYieldRule(const ParameterRegistry& registry) noexcept
: _registry(registry) {
}

void HighProductionYieldRule::onInit(ICommandDispatcher& dispatcher) {
    dispatcher.registerTimer(*this, 5000, true);
}

void HighProductionYieldRule::onStop(ICommandDispatcher& dispatcher) {
    // Ensure that the heat pump is turned off when the rule is stopped
    if (_isRequested) {
        _isRequested = false;
        dispatcher.dispatchCommand({CMD_RELAY_CTRL_OFF, getId()});
        Log.noticeln("[HIGH_PROD_RULE] Rule stopped, ensuring heat pump is turned off");
    }
}

void HighProductionYieldRule::processCommand(const Command& cmd, ICommandDispatcher& dispatcher) {
    bool dataChanged = false;
    switch (cmd.id) {
        case CMD_NOTIFY_ENERGY_BALANCE:
            _lastBalanceUpdate = millis();
            _isCommunicationOk = true;
            _currentBalance = static_cast<int32_t>(cmd.data);
            dataChanged = true;
            break;

        case CMD_NOTIFY_TEMP_TOP:
            _lastTemp = cmd.data / 100.0f;
            dataChanged = true;
            break;

        default:
            break;
    }    

    if (dataChanged) {
        checkActivationConditions(dispatcher);
    }
}

void HighProductionYieldRule::checkActivationConditions(ICommandDispatcher& dispatcher) {
    uint32_t now = millis();
    const HighProdParams cfg = _registry.getConfig<HighProdParams>(getId());
    const uint32_t minRunTimeMs   = static_cast<uint32_t>(cfg.minRunTime) * 60UL * 1000UL;
    const uint32_t confirmationMs = static_cast<uint32_t>(cfg.confirmTime) * 60UL * 1000UL;

        if (!_isRequested) {
            if (_currentBalance <= cfg.pvThreshold) {
                if (!_productionArmed) {
                    _productionArmed = true;
                    _productionStartTime = now;
                    Log.verboseln("[HIGH_PROD_RULE] Detected potential high production (balance: %d W), starting confirmation timer", _currentBalance);
                }
                
                if ((now - _productionStartTime >= confirmationMs) && (_lastTemp <= cfg.maxTemp)) {
                    activate(dispatcher);
                }
            } else {
                // not enough production.... 
                _productionArmed = false;
                _productionStartTime = 0;
            }
        } 
        else {
            bool tempReached = (_lastTemp >= cfg.maxTemp);
            bool importTooHigh = (_currentBalance >= static_cast<int32_t>(cfg.importLimit));
            bool minTimePassed = (now - _activationTimestamp >= minRunTimeMs);

            if (minTimePassed && (tempReached || importTooHigh)) {
                deactivate(dispatcher, tempReached, importTooHigh);
            }
        }
}

void HighProductionYieldRule::onTimer(ICommandDispatcher& dispatcher) {
    uint32_t now = millis();
    const HighProdParams cfg = _registry.getConfig<HighProdParams>(getId());
    const uint32_t watchdogMs  = static_cast<uint32_t>(cfg.watchdogTime) * 60UL * 1000UL;
    const uint32_t minRunTimeMs = static_cast<uint32_t>(cfg.minRunTime) * 60UL * 1000UL;

    // Sprawdzamy, czy nie minęło zbyt dużo czasu od ostatniej paczki danych
    if (_isRequested) {
        bool communicationLost = (now - _lastBalanceUpdate > watchdogMs);
        bool minTimePassed = (now - _activationTimestamp >= minRunTimeMs);

        if (communicationLost) {
            if (minTimePassed) {
                Log.errorln("[HIGH_PROD_RULE] WATCHDOG: Connection lost and min run time reached - STOP");
                _isRequested = false;
                _productionArmed = false;
                _productionStartTime = 0;
                dispatcher.dispatchCommand({CMD_RELAY_CTRL_OFF, getId()});
            } 
        }
    }        
}

void HighProductionYieldRule::activate(ICommandDispatcher& dispatcher) {
    _isRequested = true;
    _activationTimestamp = millis();
    dispatcher.dispatchCommand({CMD_RELAY_CTRL_ON, getId()});
    Log.infoln("[HIGH_PROD_RULE] PV Surplus detected, starting HP");
}

void HighProductionYieldRule::deactivate(ICommandDispatcher& dispatcher, bool dueToTemp, bool dueToImport) {
    _isRequested = false;
    dispatcher.dispatchCommand({CMD_RELAY_CTRL_OFF, getId()});
    Log.noticeln("[HIGH_PROD_RULE] Stopping HP (Temp reached - %s, high import - %s)", getName(), dueToTemp ? "YES" : "NO", dueToImport ? "YES" : "NO");
}
