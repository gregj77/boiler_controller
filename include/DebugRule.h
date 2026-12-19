#pragma once

#include <IRule.h>
#include "RuleSetup.h"

class BoilerController;
class ParameterRegistry;
class ICommandDispatcher;

// Manual debug override.  While it runs it is the *only* enabled rule: it drives
// the MCP41010 digital pot to a raw 0..255 step and sets the heat-pump relay
// directly, both taken from its two config registers:
//
//   256  "Debug pot step"     0..255  raw wiper step
//   257  "Debug relay state"  0..1    relay off / on
//
// The host command CMD_DEBUG_OVERRIDE (ID 5) is what takes over: RuleEngine
// enables this rule exclusively (disabling every other rule) and then asks it to
// apply the two values.  It is intended for bring-up / hardware checks and
// deliberately bypasses the normal °C -> resistance -> step mapping.
class DebugRule final : public IRule {
    private:
        BoilerController& _boilerController;
        const ParameterRegistry& _registry;

        void applyOutputs();

    public:
        explicit DebugRule(BoilerController& boilerController, const ParameterRegistry& registry) noexcept;

        DebugRule(const DebugRule&) = delete;
        DebugRule(DebugRule&&) = delete;
        DebugRule& operator=(const DebugRule&) = delete;
        DebugRule& operator=(DebugRule&&) = delete;

        const char* getName() const override { return "DebugOverride"; }
        uint16_t getId() const override { return DEBUG_RULE_ID; }

        void onInit(ICommandDispatcher& dispatcher) override;
        void processCommand(const Command& cmd, ICommandDispatcher& dispatcher) override;
        void onStop(ICommandDispatcher& dispatcher) override;
};
