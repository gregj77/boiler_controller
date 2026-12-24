#pragma once

#include <Arduino.h>

struct Command {
    uint16_t id;
    int32_t data;
};

// ───────────────────────────────────────────────────────────────────────────
//  Command sets, split by audience.
//
//  * HostCommandID     — the Modbus master is allowed to send these.  A few of
//                        them are also emitted internally (e.g. the sensor-error
//                        trip, which the application raises too).
//  * InternalCommandID — rule / application IPC only.  A master must never send
//                        these; RuleEngine::dispatchHostCommand() rejects them.
//
//  Both are unscoped enums so the shared CMD_* names stay usable everywhere.
// ───────────────────────────────────────────────────────────────────────────

enum HostCommandID : uint16_t {
    CMD_SET_RULES_MASK          = 1,    // set the enabled-rules bitmask (data = mask)
    CMD_CLEAR_CONFIG            = 2,    // reset config overrides for the rules in the bitmask
    CMD_TRIGGER_RULE            = 3,    // enable + start the rules in the bitmask (data = mask)
    CMD_CANCEL_RULE             = 4,    // stop the rules in the bitmask, keep them enabled
    CMD_DEBUG_OVERRIDE          = 5,    // manual debug: debug rule takes over (data unused)
    CMD_NOTIFY_ENERGY_BALANCE   = 102,  // grid power balance in W (external meter)
    CMD_TOP_SENSOR_ERROR        = 201,  // remote trip: emergency stop (also raised internally)
    CMD_BOTTOM_SENSOR_ERROR     = 202,  // remote trip: emergency stop (also raised internally)
};

// Rule bit owned by DebugRule (include/DebugRule.h).  The engine needs to know it
// to implement CMD_DEBUG_OVERRIDE: the command makes this the only enabled rule
// (every other rule is disabled) and then applies the pot step / relay state held
// in the two debug config registers (256 / 257).
constexpr uint16_t DEBUG_RULE_ID = 1u << 7;   // 0x0080

enum InternalCommandID : uint16_t {
    CMD_RELAY_CTRL_ON           = 10,   // request heat-pump on (data = requester ID)
    CMD_RELAY_CTRL_OFF          = 11,   // release heat-pump request (data = requester ID)

    // Boiler setpoint ladder.  The command ID *is* the requested temperature in °C,
    // so the usable span is 25…89 °C (90 = "no request").  Any integer in that span
    // is a valid request — these constants just name the rungs of a 5 °C grid.
    CMD_BOILER_25_DEGREES       = 25,   // request boiler 25 °C (data = requester ID)
    CMD_BOILER_30_DEGREES       = 30,
    CMD_BOILER_35_DEGREES       = 35,
    CMD_BOILER_40_DEGREES       = 40,
    CMD_BOILER_45_DEGREES       = 45,
    CMD_BOILER_50_DEGREES       = 50,
    CMD_BOILER_55_DEGREES       = 55,
    CMD_BOILER_60_DEGREES       = 60,
    CMD_BOILER_65_DEGREES       = 65,
    CMD_BOILER_70_DEGREES       = 70,
    CMD_BOILER_75_DEGREES       = 75,
    CMD_BOILER_80_DEGREES       = 80,
    CMD_BOILER_85_DEGREES       = 85,
    CMD_BOILER_OFF              = 90,   // release the boiler request (data = requester ID)

    CMD_NOTIFY_TEMP_TOP         = 100,  // new top temperature, data = temp × 100
    CMD_NOTIFY_TEMP_BOTTOM      = 101,  // new bottom temperature, data = temp × 100

    CMD_BOILER_PROGRESS         = 300,  // heating progress report
    CMD_HEAT_PUMP_REQUESTS      = 301,  // heat-pump request count report
    CMD_BOILER_SETPOINT         = 302,  // requested setpoint temperature (°C)
    CMD_BOILER_OUTPUT           = 303,  // emulated output temperature fed to the boiler (°C)
};

// True when `id` belongs to the host command set — the only commands a Modbus
// master is allowed to send.
inline bool isHostCommand(uint16_t id) {
    switch (id) {
        case CMD_SET_RULES_MASK:
        case CMD_CLEAR_CONFIG:
        case CMD_TRIGGER_RULE:
        case CMD_CANCEL_RULE:
        case CMD_DEBUG_OVERRIDE:
        case CMD_NOTIFY_ENERGY_BALANCE:
        case CMD_TOP_SENSOR_ERROR:
        case CMD_BOTTOM_SENSOR_ERROR:
            return true;
        default:
            return false;
    }
}

// ───────────────────────────────────────────────────────────────────────────
//  Rule lifecycle
// ───────────────────────────────────────────────────────────────────────────

// A rule is *enabled* (policy: is it allowed to act?) and, independently,
// *running* (state: is it executing right now?).  RuleState tracks both and
// also records why a rule that is enabled ended up not running.
enum class RuleState : uint8_t {
    Disabled  = 0,   // not enabled by policy
    Idle      = 1,   // enabled, not running (cancelled, or not started yet)
    Running   = 2,   // enabled and executing
    Completed = 3,   // enabled, finished its cycle normally
    Tripped   = 4,   // enabled, stopped by an internal safety / fault
};

// Reason a rule reports when it stops itself via ICommandDispatcher::stopRule().
enum class StopReason : uint8_t {
    Completed,   // the rule finished its job (one-shot cycle done)
    Tripped,     // the rule stopped for safety / fault
};
