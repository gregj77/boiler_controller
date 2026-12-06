#include <Arduino.h>
#include <ArduinoLog.h>
#include "HotWaterBoostRule.h"
#include "ParameterRegistry.h"
#include "RuleSetup.h"
#include "ICommandDispatcher.h"

HotWaterBoostRule::HotWaterBoostRule(const ParameterRegistry& registry) noexcept
: _registry(registry) {
}

void HotWaterBoostRule::onInit(ICommandDispatcher& dispatcher) {      
    const HotWaterBoostParams cfg = _registry.getConfig<HotWaterBoostParams>(getId());
    // The command ID *is* the requested temperature, so the configured upper threshold
    // is dispatched directly (the ladder spans 25…89 °C — enforced by the reg 216 range).
    dispatcher.dispatchCommand({cfg.targetTemp, getId()});
    Log.noticeln("[HOT_WATER_BOOST_RULE] Hot water boost activated, requesting %d °C", cfg.targetTemp);
}

void HotWaterBoostRule::processCommand(const Command& cmd, ICommandDispatcher& dispatcher) {
    if (cmd.id != CMD_NOTIFY_TEMP_TOP) {
        return;
    }
    
    const HotWaterBoostParams cfg = _registry.getConfig<HotWaterBoostParams>(getId());
    float currentTemp = cmd.data / 100.0f;
    if (currentTemp >= cfg.targetTemp) {
        dispatcher.dispatchCommand({CMD_BOILER_OFF, getId()});  
        dispatcher.stopRule(*this, StopReason::Completed);
        Log.noticeln("[HOT_WATER_BOOST_RULE] Target temperature reached (%F °C), deactivating hot water boost", currentTemp);
    }
}   

void HotWaterBoostRule::onStop(ICommandDispatcher& dispatcher) {
    dispatcher.dispatchCommand({CMD_BOILER_OFF, getId()});  
}