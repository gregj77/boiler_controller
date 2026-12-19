#include "RuleEngine.h"
#include "ParameterRegistry.h"
#include <ArduinoLog.h>
#include <cstdio>
#include <projdefs.h>

// Out-of-class definitions for the persisted-policy keys (C++11).
constexpr const char* RuleEngine::NVS_NAMESPACE;
constexpr const char* RuleEngine::NVS_ENABLED_KEY;
constexpr const char* RuleEngine::NVS_COMPLETED_KEY;
constexpr const char* RuleEngine::NVS_TRIPPED_KEY;
constexpr const char* RuleEngine::NVS_STOPPED_KEY;

RuleEngine::RuleEngine(ParameterRegistry& parameterRegistry) noexcept
     : _enabledRulesMask(0)
     , _runningRulesMask(0)
     , _completedMask(0)
     , _trippedMask(0)
     , _stoppedMask(0)
     , _lastRejectedHostCommand(0)
     , _heatingProgress(0)
     , _heatPumpRequests(0)
     // Start at the 90 °C off sentinel ("no demand"): input register 3 is assembled from these two
     // fields, so without it the very first reply would report 0 — which the boiler reads as
     // "heat at maximum" — until the first command of a rule has been processed.
     , _boilerSetpoint(static_cast<uint16_t>(InternalCommandID::CMD_BOILER_OFF))
     , _boilerOutputTemp(static_cast<uint16_t>(InternalCommandID::CMD_BOILER_OFF))
     , _parameterRegistry(parameterRegistry)
     , _nvsReady(false) {
    for (uint8_t bit = 0; bit < RULE_BIT_COUNT; ++bit) {
        _ruleStates[bit] = RuleState::Disabled;
    }
    _commandQueue = xQueueCreate(20, sizeof(Command));
}

RuleEngine::~RuleEngine() {
    if (_nvsReady) {
        _prefs.end();
        _nvsReady = false;
    }
}

void RuleEngine::init() {
    // Restore the persisted policy before starting anything, so an explicit
    // enable/disable from an earlier session stays in effect after a reboot.
    uint16_t stoppedMask = 0;
    if (_prefs.begin(NVS_NAMESPACE, false)) {
        _nvsReady = true;

        // A rule-ID bit-layout change invalidates the persisted masks.
        const uint16_t storedVersion = _prefs.getUShort(NVS_VERSION_KEY, 0);
        if (storedVersion != NVS_LAYOUT_VERSION) {
            Log.warningln("[RULE_ENGINE] NVS layout changed (v%u -> v%u), discarding persisted state",
                          storedVersion, NVS_LAYOUT_VERSION);
            _prefs.clear();
            _prefs.putUShort(NVS_VERSION_KEY, NVS_LAYOUT_VERSION);
        } else if (_prefs.isKey(NVS_ENABLED_KEY)) {
            const uint16_t storedEnabled   = _prefs.getUShort(NVS_ENABLED_KEY, 0);
            const uint16_t storedCompleted = _prefs.getUShort(NVS_COMPLETED_KEY, 0);
            const uint16_t storedTripped   = _prefs.getUShort(NVS_TRIPPED_KEY, 0);
            // Rules the operator stopped explicitly keep that state: a rule cancelled before the
            // reboot must *not* start again by itself.  Mask with the policy so a stale entry
            // cannot resurrect a disabled rule.
            stoppedMask = static_cast<uint16_t>(_prefs.getUShort(NVS_STOPPED_KEY, 0) & storedEnabled);
            // NB: ArduinoLog's %X already renders a zero-padded '0x' + 4 hex digits; it
            // has no width/pad modifiers, so "%04X" would literally print "0x4X".
            Log.infoln("[RULE_ENGINE] Restored state: enabled %X, completed %X, tripped %X, stopped %X",
                       storedEnabled, storedCompleted, storedTripped, stoppedMask);
            for (auto& slot : _rules) {
                const uint16_t bit = slot.rule->getId();
                if ((storedTripped & bit) != 0) {
                    // Safety stop: stay latched off until explicitly re-triggered.
                    slot.state = RuleState::Tripped;
                    Log.noticeln("[RULE_ENGINE] Rule '%s' stays tripped (latched before the reboot)",
                                 slot.rule->getName());
                } else if ((storedCompleted & bit) != 0) {
                    // One-shot that already finished: must not run again on its own.
                    slot.state = RuleState::Completed;
                    Log.noticeln("[RULE_ENGINE] Rule '%s' stays completed (latched before the reboot)",
                                 slot.rule->getName());
                } else {
                    slot.state = ((storedEnabled & bit) != 0) ? RuleState::Idle
                                                             : RuleState::Disabled;
                }
            }
        } else {
            Log.infoln("[RULE_ENGINE] No persisted state; using compiled defaults %X",
                       _enabledRulesMask);
        }
    } else {
        Log.errorln("[RULE_ENGINE] Failed to open NVS namespace '%s'; using compiled defaults",
                    NVS_NAMESPACE);
    }

    for (auto& slot : _rules) {
        if (slot.state == RuleState::Idle) {
            if ((stoppedMask & slot.rule->getId()) != 0) {
                // Deliberately stopped before the reboot: report Idle, do not start it.
                Log.noticeln("[RULE_ENGINE] Rule '%s' stays stopped (was cancelled before the reboot)",
                             slot.rule->getName());
                continue;
            }
            Log.noticeln("[RULE_ENGINE] Initializing rule '%s'", slot.rule->getName());
            slot.state = RuleState::Running;
            slot.rule->onInit(*this);
        }
    }
    recomputeMasks();
    Log.noticeln("[RULE_ENGINE] Rule engine initialized with %d rules", _rules.size());
}

void RuleEngine::dispatchCommand(const Command& cmd) {
    if (xQueueSend(_commandQueue, &cmd, 0) == errQUEUE_FULL) {
        Log.warningln("[RULE_ENGINE] Command queue full, failed to send command ID: %d", cmd.id);
    }
}

void RuleEngine::dispatchHostCommand(const Command& cmd) {
    // The master may only send the host command set.  Everything else is rule
    // IPC; accepting it would let a master spoof sensor data or drive hardware
    // directly, bypassing the rules.
    if (!isHostCommand(cmd.id)) {
        _lastRejectedHostCommand = cmd.id;
        Log.warningln("[RULE_ENGINE] Host command %d rejected: internal-only command", cmd.id);
        return;
    }
    dispatchCommand(cmd);
}

void RuleEngine::registerRule(std::unique_ptr<IRule> rule, bool enabled) {
    _rules.emplace_back(std::move(rule), enabled ? RuleState::Idle : RuleState::Disabled);
    recomputeMasks();
}

void RuleEngine::stopRule(IRule& rule, StopReason reason) {
    for (auto& slot : _rules) {
        if (slot.rule.get() == &rule) {
            if (slot.isRunning()) {
                slot.isTimerActive = false;
                slot.state = (reason == StopReason::Tripped) ? RuleState::Tripped
                                                             : RuleState::Completed;
                slot.rule->onStop(*this);
                recomputeMasks();
                persistState();     // latch the self-stop so it survives a reboot
                Log.noticeln("[RULE_ENGINE] Rule '%s' stopped (%s)", rule.getName(),
                             (reason == StopReason::Tripped) ? "tripped" : "completed");
            }
            return;
        }
    }
    Log.warningln("[RULE_ENGINE] Attempted to stop unknown rule '%s'", rule.getName());
}

void RuleEngine::registerTimer(IRule& sender, uint32_t intervalMillis, bool recurring) {
    for (auto& slot : _rules) {
        if (slot.rule.get() == &sender) {
            slot.lastTick = millis();
            slot.intervalMillis = intervalMillis;
            slot.isRecurring = recurring;
            slot.isTimerActive = intervalMillis != 0;
            Log.noticeln("[RULE_ENGINE] Registered timer for rule '%s' with interval %d ms", sender.getName(), intervalMillis);
            return;
        }
    }
    Log.warningln("[RULE_ENGINE] Attempted to register timer for unknown rule '%s'", sender.getName());
}

void RuleEngine::processCommands() {
    onCheckTimers();
    onProcessCommand();
}

void RuleEngine::onCheckTimers() {
    uint32_t now = millis();
    if (now - _lastTick < CMD_READ_INTERVAL_MILLIS) {
        return;
    }

    _lastTick = now;
    for (auto& slot : _rules) {
        if (!slot.isTimerActive || !slot.isRunning()) {
            continue;
        }

        if (now - slot.lastTick >= slot.intervalMillis) {

            if (slot.isRecurring) {
                slot.lastTick += slot.intervalMillis;
                if (now - slot.lastTick >= slot.intervalMillis) {
                    slot.lastTick = now;
                }
            } else {
                slot.isTimerActive = false;
            }
        
            Log.verboseln("[RULE_ENGINE] Timer triggered for rule '%s'", slot.rule->getName());
            slot.rule->onTimer(*this);
        }
    }        
}

void RuleEngine::onProcessCommand() {
    Command cmd;
    static TickType_t delay = pdMS_TO_TICKS(CMD_READ_INTERVAL_MILLIS);
    if (xQueueReceive(_commandQueue, &cmd, delay) == pdTRUE) {
        Log.verboseln("[RULE_ENGINE] Processing command ID: %d, Data: %d", cmd.id, cmd.data);
        const uint16_t id = cmd.id;

        switch (id) {
            case CMD_SET_RULES_MASK:
                handleSetRulesMask(static_cast<uint16_t>(cmd.data));
                break;

            case CMD_TRIGGER_RULE:
                handleTriggerRules(static_cast<uint16_t>(cmd.data));
                break;

            case CMD_CANCEL_RULE:
                handleCancelRules(static_cast<uint16_t>(cmd.data));
                break;

            case CMD_DEBUG_OVERRIDE:
                // Manual debug override: the debug rule takes exclusive control of the
                // hardware.  Narrow the policy to just that rule, (re)start it from any
                // latched state, and only then let it apply the pot step / relay state —
                // after this pass the other rules' onStop() handlers have already
                // released the relay and driven the pot to idle, so the debug values
                // are the ones that survive.
                handleSetRulesMask(DEBUG_RULE_ID);
                handleTriggerRules(DEBUG_RULE_ID);
                for (auto& slot : _rules) {
                    if (slot.rule->getId() == DEBUG_RULE_ID && slot.isRunning()) {
                        slot.rule->processCommand(cmd, *this);
                    }
                }
                break;

            case CMD_CLEAR_CONFIG: {
                // 32-bit: low half = rule config groups, high half = system groups.
                const uint32_t mask = static_cast<uint32_t>(cmd.data);
                // The mask is 32-bit, which %X (16-bit) cannot render; format it by hand.
                char maskText[11];
                snprintf(maskText, sizeof(maskText), "0x%08lX", static_cast<unsigned long>(mask));
                Log.infoln("[RULE_ENGINE] Received clear-config command, group mask %s", maskText);
                _parameterRegistry.clearOverrides(mask);
                break;
            }
            case CMD_BOILER_PROGRESS: {
                    int progress = cmd.data;
                    if (progress < 0) {
                        Log.warningln("[RULE_ENGINE] Received error code %d for boiler progress, check boiler status!", progress);
                        _heatingProgress = 0xffff;
                    } else {
                        _heatingProgress = static_cast<uint16_t>(progress);
                    }
                    Log.verboseln("[RULE_ENGINE] Updated heating progress to %d", _heatingProgress);                
                }
                break;

            case CMD_HEAT_PUMP_REQUESTS:
                _heatPumpRequests = static_cast<uint16_t>(cmd.data);
                Log.verboseln("[RULE_ENGINE] Updated heat pump requests count to %d", _heatPumpRequests);
                break;

            case CMD_BOILER_SETPOINT:
                _boilerSetpoint = static_cast<uint16_t>(cmd.data);
                Log.verboseln("[RULE_ENGINE] Updated boiler setpoint to %d °C", _boilerSetpoint);
                break;

            case CMD_BOILER_OUTPUT:
                _boilerOutputTemp = static_cast<uint16_t>(cmd.data);
                Log.verboseln("[RULE_ENGINE] Updated boiler output temperature to %d °C", _boilerOutputTemp);
                break;

            default:
                for (auto& slot : _rules) {
                    if (slot.isRunning()) {
                        slot.rule->processCommand(cmd, *this);
                    }
                }
                break;
        }
    }
}

// ───────────────────────────────────────────────────────────────────────────
//  Rule-state helpers
// ───────────────────────────────────────────────────────────────────────────

// Rule IDs are single bits (1 << n).  Return n, or RULE_BIT_COUNT when the ID
// is not a single bit (never happens for registered rules).
uint8_t RuleEngine::bitIndexOf(uint16_t ruleId) {
    uint8_t index = 0;
    while (index < RULE_BIT_COUNT && (ruleId & 0x0001u) == 0) {
        ruleId = static_cast<uint16_t>(ruleId >> 1);
        ++index;
    }
    return index;
}

// Derived state: both masks and the per-rule state table are computed from the
// slots, so they can never drift out of sync with the rules themselves.
void RuleEngine::recomputeMasks() {
    uint16_t enabledMask = 0;
    uint16_t runningMask = 0;
    uint16_t completedMask = 0;
    uint16_t trippedMask = 0;
    uint16_t stoppedMask = 0;

    for (uint8_t bit = 0; bit < RULE_BIT_COUNT; ++bit) {
        _ruleStates[bit] = RuleState::Disabled;
    }

    for (auto& slot : _rules) {
        const uint16_t ruleId = slot.rule->getId();
        if (slot.isEnabled()) {
            enabledMask |= ruleId;
        }
        if (slot.isRunning()) {
            runningMask |= ruleId;
        }
        if (slot.state == RuleState::Completed) {
            completedMask |= ruleId;
        } else if (slot.state == RuleState::Tripped) {
            trippedMask |= ruleId;
        } else if (slot.state == RuleState::Idle) {
            // Idle = the operator stopped it (CMD_CANCEL_RULE); it must not self-start.
            stoppedMask |= ruleId;
        }
        const uint8_t bit = bitIndexOf(ruleId);
        if (bit < RULE_BIT_COUNT) {
            _ruleStates[bit] = slot.state;
        }
    }

    _enabledRulesMask = enabledMask;
    _runningRulesMask = runningMask;
    _completedMask = completedMask;
    _trippedMask = trippedMask;
    _stoppedMask = stoppedMask;
}

// Persist the policy and every kind of stop (self-stop latch + operator stop) so the whole
// picture survives a reboot.  A no-op before init().
void RuleEngine::persistState() {
    if (!_nvsReady) {
        return;
    }
    // A master that re-sends the same full rules mask (declarative "here is the whole policy"
    // cycling) changes nothing in the engine — skip the flash write as well.  The current values
    // are read back instead of cached, so a wake-up from a cleared namespace still writes.
    const uint16_t storedEnabled   = _prefs.getUShort(NVS_ENABLED_KEY, 0);
    const uint16_t storedCompleted = _prefs.getUShort(NVS_COMPLETED_KEY, 0);
    const uint16_t storedTripped   = _prefs.getUShort(NVS_TRIPPED_KEY, 0);
    const uint16_t storedStopped   = _prefs.getUShort(NVS_STOPPED_KEY, 0);
    if (storedEnabled == _enabledRulesMask && storedCompleted == _completedMask
        && storedTripped == _trippedMask && storedStopped == _stoppedMask) {
        Log.verboseln("[RULE_ENGINE] Rule state unchanged, NVS write skipped");
        return;
    }

    _prefs.putUShort(NVS_ENABLED_KEY, _enabledRulesMask);
    _prefs.putUShort(NVS_COMPLETED_KEY, _completedMask);
    _prefs.putUShort(NVS_TRIPPED_KEY, _trippedMask);
    _prefs.putUShort(NVS_STOPPED_KEY, _stoppedMask);
    Log.infoln("[RULE_ENGINE] Persisted state: enabled %X, completed %X, tripped %X, stopped %X",
               _enabledRulesMask, _completedMask, _trippedMask, _stoppedMask);
}

// CMD_SET_RULES_MASK — pure policy.  A newly enabled rule starts; disabling a
// running rule stops it.  It never *restarts* a rule that already stopped
// (use CMD_TRIGGER_RULE for that).
void RuleEngine::handleSetRulesMask(uint16_t mask) {
    Log.infoln("[RULE_ENGINE] Updating enabled-rules mask to %X", mask);

    for (auto& slot : _rules) {
        const bool shouldBeEnabled = (slot.rule->getId() & mask) != 0;

        if (shouldBeEnabled && slot.state == RuleState::Disabled) {
            slot.state = RuleState::Running;
            slot.rule->onInit(*this);
            Log.noticeln("[RULE_ENGINE] Enabling rule '%s'", slot.rule->getName());
        } else if (!shouldBeEnabled && slot.state != RuleState::Disabled) {
            const bool wasRunning = slot.isRunning();
            slot.isTimerActive = false;
            slot.state = RuleState::Disabled;
            if (wasRunning) {
                slot.rule->onStop(*this);
            }
            Log.noticeln("[RULE_ENGINE] Disabling rule '%s'", slot.rule->getName());
        }
    }

    recomputeMasks();
    persistState();
}

// CMD_TRIGGER_RULE — start the rules in the mask now (enabling them if needed).
// Idempotent: a rule that is already running is left alone.
void RuleEngine::handleTriggerRules(uint16_t mask) {
    Log.infoln("[RULE_ENGINE] Trigger request for mask %X", mask);

    for (auto& slot : _rules) {
        if ((slot.rule->getId() & mask) == 0) {
            continue;
        }
        if (slot.isRunning()) {
            Log.verboseln("[RULE_ENGINE] Rule '%s' already running, trigger ignored", slot.rule->getName());
            continue;
        }
        slot.state = RuleState::Running;
        slot.rule->onInit(*this);
        Log.noticeln("[RULE_ENGINE] Triggered rule '%s'", slot.rule->getName());
    }

    recomputeMasks();
    persistState();
}

// CMD_CANCEL_RULE — stop the rules in the mask but keep them enabled, so they
// can be triggered again without touching the enabled mask.
void RuleEngine::handleCancelRules(uint16_t mask) {
    Log.infoln("[RULE_ENGINE] Cancel request for mask %X", mask);

    for (auto& slot : _rules) {
        if ((slot.rule->getId() & mask) == 0) {
            continue;
        }
        if (!slot.isRunning()) {
            continue;
        }
        slot.isTimerActive = false;
        slot.state = RuleState::Idle;
        slot.rule->onStop(*this);
        Log.noticeln("[RULE_ENGINE] Cancelled rule '%s'", slot.rule->getName());
    }

    recomputeMasks();
    persistState();     // an operator stop must survive a reboot, like the self-stop latch
}
