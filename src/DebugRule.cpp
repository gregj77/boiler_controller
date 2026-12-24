#include "DebugRule.h"
#include "BoilerController.h"
#include "ParameterRegistry.h"
#include "ICommandDispatcher.h"
#include "RuleSetup.h"
#include <ArduinoLog.h>

DebugRule::DebugRule(BoilerController& boilerController, const ParameterRegistry& registry) noexcept
: _boilerController(boilerController)
, _registry(registry) {
}

void DebugRule::onInit(ICommandDispatcher& dispatcher) {
    // CMD_DEBUG_OVERRIDE has already narrowed the policy down to just this rule
    // (see RuleEngine::onProcessCommand), so nothing else is touching the pot or
    // the relay.  Apply the configured values and report what we did.
    (void)dispatcher;
    applyOutputs();
    Log.noticeln("[DEBUG_RULE] Debug override active (pot step %d, relay %s); all other rules disabled",
                 _registry.getConfig<DebugParams>(getId()).potStep,
                 _boilerController.isHeatPumpEnabled() ? "ON" : "OFF");
}

void DebugRule::processCommand(const Command& cmd, ICommandDispatcher& dispatcher) {
    // Re-applied on every CMD_DEBUG_OVERRIDE, so the master can change the two
    // config registers and then re-send the command to push them to the hardware.
    if (cmd.id == CMD_DEBUG_OVERRIDE) {
        (void)dispatcher;
        applyOutputs();
    }
}

void DebugRule::onStop(ICommandDispatcher& dispatcher) {
    // Hand the hardware back in a safe state: relay open, pot at the boiler idle
    // position (90 °C), so a stopped debug override cannot keep firing the boiler.
    (void)dispatcher;
    _boilerController.toggleHeatPump(false);
    _boilerController.setOutputTemperature(static_cast<float>(InternalCommandID::CMD_BOILER_OFF));
    Log.noticeln("[DEBUG_RULE] Debug override stopped, hardware released (relay off, pot idle)");
}

void DebugRule::applyOutputs() {
    const DebugParams cfg = _registry.getConfig<DebugParams>(getId());

    bool changed = false;

    if (_boilerController.getOutputStep() != cfg.potStep) {
        _boilerController.setOutputStep(cfg.potStep);
        changed = true;
    }

    const bool relayOn = (cfg.relay != 0);
    if (_boilerController.isHeatPumpEnabled() != relayOn) {
        _boilerController.toggleHeatPump(relayOn);
        changed = true;
    }

    if (changed) {
        Log.noticeln("[DEBUG_RULE] Applied debug override: pot step %d, relay %s",
                     cfg.potStep, relayOn ? "ON" : "OFF");
    } else {
        Log.verboseln("[DEBUG_RULE] Debug override already applied (pot step %d, relay %s)",
                      cfg.potStep, relayOn ? "ON" : "OFF");
    }
}
