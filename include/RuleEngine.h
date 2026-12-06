#pragma once

#include <Arduino.h>
#include <vector>
#include <functional>
#include <memory>
#include <vector>
#include <Preferences.h>
#include "IRule.h"
#include "ICommandDispatcher.h"
#include "RuleSetup.h"

class ParameterRegistry;

class RuleEngine final : public ICommandDispatcher {
private:
    QueueHandle_t _commandQueue;
    static constexpr int CMD_READ_INTERVAL_MILLIS = 1000;

    struct RuleSlot {
        std::unique_ptr<IRule> rule;
        RuleState state;

        uint32_t intervalMillis;
        uint32_t lastTick;
        bool isRecurring;
        bool isTimerActive;

        RuleSlot(std::unique_ptr<IRule> rule, RuleState initialState = RuleState::Idle)
            : rule(std::move(rule))
            , state(initialState)
            , intervalMillis(0)
            , lastTick(0)
            , isRecurring(false)
            , isTimerActive(false) {
        }

        bool isEnabled() const { return state != RuleState::Disabled; }
        bool isRunning() const { return state == RuleState::Running; }
    };

    static constexpr uint8_t RULE_BIT_COUNT = 16;

    std::vector<RuleSlot> _rules;
    uint32_t _lastTick;
    uint16_t _enabledRulesMask;
    uint16_t _runningRulesMask;
    uint16_t _completedMask;
    uint16_t _trippedMask;
    uint16_t _stoppedMask;
    RuleState _ruleStates[RULE_BIT_COUNT];
    uint16_t _lastRejectedHostCommand;
    uint16_t _heatingProgress;
    uint16_t _heatPumpRequests;
    uint16_t _boilerSetpoint;
    uint16_t _boilerOutputTemp;

    ParameterRegistry& _parameterRegistry;

    // Persisted policy + stop latches, so they survive a reboot:
    //   enabled   — the rules the user allows to act (policy)
    //   completed — one-shots that already finished (must not run again by themselves)
    //   tripped   — rules stopped by safety (stay off until re-triggered)
    //   stopped   — rules the operator stopped explicitly (CMD_CANCEL_RULE): they stay
    //               Idle across a reboot instead of starting again by themselves
    Preferences _prefs;
    bool _nvsReady;
    static constexpr const char* NVS_NAMESPACE = "boiler_rules";
    static constexpr const char* NVS_ENABLED_KEY = "enabled";
    static constexpr const char* NVS_COMPLETED_KEY = "completed";
    static constexpr const char* NVS_TRIPPED_KEY = "tripped";
    static constexpr const char* NVS_STOPPED_KEY = "stopped";
    // Bumped whenever the rule-ID bit layout changes, so stale persisted masks
    // (which encode rule bit positions) are discarded instead of misapplied.
    static constexpr uint16_t NVS_LAYOUT_VERSION = 2;
    static constexpr const char* NVS_VERSION_KEY = "ver";

    void onCheckTimers();
    void onProcessCommand();
    void recomputeMasks();
    void persistState();
    void handleSetRulesMask(uint16_t mask);
    void handleTriggerRules(uint16_t mask);
    void handleCancelRules(uint16_t mask);

    static uint8_t bitIndexOf(uint16_t ruleId);

public:
    explicit RuleEngine(ParameterRegistry& parameterRegistry) noexcept;
    ~RuleEngine();

    void init();

    void processCommands(); 

    void dispatchCommand(const Command& cmd) override;

    // Entry point for commands arriving from the Modbus master.  Commands that
    // are not in the host set (see isHostCommand()) are rejected and logged.
    void dispatchHostCommand(const Command& cmd);

    void registerTimer(IRule& sender, uint32_t intervalMillis, bool recurring) override;

    void stopRule(IRule& rule, StopReason reason) override;

    void registerRule(std::unique_ptr<IRule> rule, bool enabled);

    uint16_t getEnabledRulesMask() const { return _enabledRulesMask; }
    uint16_t getRunningRulesMask() const { return _runningRulesMask; }
    uint16_t getLastRejectedHostCommand() const { return _lastRejectedHostCommand; }
    RuleState getRuleState(uint8_t bitpos) const {
        return (bitpos < RULE_BIT_COUNT) ? _ruleStates[bitpos] : RuleState::Disabled;
    }
    uint16_t getHeatingProgress() const { return _heatingProgress; };
    uint16_t getHeatPumpRequests() const { return _heatPumpRequests; };
    uint16_t getBoilerSetpoint() const { return _boilerSetpoint; };
    uint16_t getBoilerOutputTemp() const { return _boilerOutputTemp; };

    RuleEngine(const RuleEngine&) = delete;
    RuleEngine(RuleEngine&&) = delete;
    RuleEngine& operator=(const RuleEngine&) = delete;
    RuleEngine& operator=(RuleEngine&&) = delete;
};
