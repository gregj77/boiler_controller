#pragma once

#include <cstdint>

// ───────────────────────────────────────────────────────────────────────────
//  RegisterMap — the Modbus address constants, in one place.
//
//  Two transports serve the *same* numbering, so the addresses can no longer
//  live as private #defines inside one driver: RegisterImage (shared read
//  model), ModbusDriver (RTU) and ModbusTcpServer all address the same map.
//
//  INPUT registers (FC 04)                       HOLDING registers (FC 03/06/16)
//  0   top tank temperature                      21  device id (0)
//  1   bottom tank temperature                   22  device id (slave id)
//  2   boiler relay                              200+ parameter block (ParameterRegistry)
//  3   boiler temps (setpoint | given)           300  transport selector (RTU only)
//  4   heating progress                          1000 command id
//  5   heat-pump request count                   1001 command data high
//  6   running rules mask                        1002 command data low
//  7   enabled rules mask
//  8..23  per-rule lifecycle state (8 + bit)
//  24  config override mask (low half)
//  25  config write status
//  26  last rejected host command
//  27  system override mask (high half)
// ───────────────────────────────────────────────────────────────────────────

namespace registermap {

    // ── input registers ────────────────────────────────────────────────────
    constexpr uint16_t TOP_TANK_TEMP_REGISTER        = 0;
    constexpr uint16_t BOTTOM_TANK_TEMP_REGISTER     = 1;
    constexpr uint16_t BOILER_RELAY_REGISTER         = 2;
    constexpr uint16_t BOILER_TEMPS_REGISTER         = 3;
    constexpr uint16_t BOILER_PROGRESS_REGISTER      = 4;
    constexpr uint16_t HEAT_PUMP_REQUESTS_REGISTER   = 5;
    constexpr uint16_t RUNNING_RULES_MASK_REGISTER   = 6;
    constexpr uint16_t ENABLED_RULES_MASK_REGISTER   = 7;
    constexpr uint16_t RULE_STATE_BASE_REGISTER      = 8;
    constexpr uint16_t RULE_COUNT                    = 16;
    constexpr uint16_t CONFIG_OVERRIDE_MASK_REGISTER = 24;
    constexpr uint16_t CONFIG_WRITE_STATUS_REGISTER  = 25;
    constexpr uint16_t HOST_CMD_REJECT_REGISTER      = 26;
    constexpr uint16_t SYSTEM_OVERRIDE_MASK_REGISTER = 27;

    // Highest input register + 1 = size of a flat input bank (0..27 → 28).
    constexpr uint16_t INPUT_REGISTER_COUNT = SYSTEM_OVERRIDE_MASK_REGISTER + 1;

    // ── holding registers ──────────────────────────────────────────────────
    constexpr uint16_t DEVICE_ID_REGISTER = 21;   // 21 = 0, 22 = slave id
    constexpr uint16_t TRANSPORT_SELECTOR_REG = 300;  // RTU/console selector (read-model mirror)
    // Command block (holding 1000..1002): command id plus the 32-bit command data
    // as 1001 = high word, 1002 = low word. This is the original RS485 layout and
    // the one the adapter (functions/watertank/payloads.kt) and
    // communication_interface.md both document, so it must not be flipped.
    constexpr uint16_t CMD_TYPE_REG       = 1000;
    constexpr uint16_t CMD_HIGH_REG       = 1001;   // data high word
    constexpr uint16_t CMD_LOW_REG        = 1002;   // data low word

    // ── encoding constants ─────────────────────────────────────────────────
    // "No demand" sentinel, in whole °C, shared by the setpoint and the value
    // given to the boiler (90 = the boiler's own idle/off reading).
    constexpr uint16_t BOILER_OFF_CELSIUS = 90;
    // The boiler status byte saturates here before it is packed into register 3.
    constexpr uint16_t BOILER_TEMP_MAX_CELSIUS = 100;
}