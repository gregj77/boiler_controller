#include "RegisterImage.h"

#include "ParameterRegistry.h"
#include "RuleEngine.h"

#include <ArduinoLog.h>

namespace {
    // Same grace the old ModbusDriver gave its register mutex.
    constexpr uint32_t LOCK_TIMEOUT_TICKS = pdMS_TO_TICKS(50);
}

RegisterImage::RegisterImage(const ParameterRegistry& registry, uint8_t slaveId) noexcept
: _registry(registry)
, _slaveId(slaveId)
, _lock(xSemaphoreCreateMutex())
, _input{}
, _boilerSetpoint(registermap::BOILER_OFF_CELSIUS)
, _boilerOutput(registermap::BOILER_OFF_CELSIUS)
, _transportMode(0)
// 0xFFFF so the first packed value is logged, mirroring the old change-gated trace.
, _lastBoilerTempsPacked(0xFFFF) {
    repackBoilerTemps();
}

RegisterImage::~RegisterImage() {
    if (_lock != nullptr) {
        vSemaphoreDelete(_lock);
        _lock = nullptr;
    }
}

// ── telemetry ─────────────────────────────────────────────────────────────

void RegisterImage::setTopTemperature(float temperature, TempReading status) {
    const uint16_t packed = packTemperature(temperature, status);
    if (xSemaphoreTake(_lock, LOCK_TIMEOUT_TICKS) == pdTRUE) {
        _input[registermap::TOP_TANK_TEMP_REGISTER] = packed;
        xSemaphoreGive(_lock);
    }
}

void RegisterImage::setBottomTemperature(float temperature, TempReading status) {
    const uint16_t packed = packTemperature(temperature, status);
    if (xSemaphoreTake(_lock, LOCK_TIMEOUT_TICKS) == pdTRUE) {
        _input[registermap::BOTTOM_TANK_TEMP_REGISTER] = packed;
        xSemaphoreGive(_lock);
    }
}

void RegisterImage::setBoilerRelay(bool on) {
    Log.verboseln("[REG] boiler relay = %s", on ? "ON" : "OFF");
    if (xSemaphoreTake(_lock, LOCK_TIMEOUT_TICKS) == pdTRUE) {
        _input[registermap::BOILER_RELAY_REGISTER] = on ? 1 : 0;
        xSemaphoreGive(_lock);
    }
}

void RegisterImage::setBoilerSetpoint(uint16_t celsius) {
    if (xSemaphoreTake(_lock, LOCK_TIMEOUT_TICKS) == pdTRUE) {
        _boilerSetpoint = celsius;
        repackBoilerTemps();
        xSemaphoreGive(_lock);
    }
}

void RegisterImage::setBoilerOutput(uint16_t celsius) {
    if (xSemaphoreTake(_lock, LOCK_TIMEOUT_TICKS) == pdTRUE) {
        _boilerOutput = celsius;
        repackBoilerTemps();
        xSemaphoreGive(_lock);
    }
}

void RegisterImage::setHeatingProgress(uint16_t progress) {
    if (xSemaphoreTake(_lock, LOCK_TIMEOUT_TICKS) == pdTRUE) {
        _input[registermap::BOILER_PROGRESS_REGISTER] = progress;
        xSemaphoreGive(_lock);
    }
}

void RegisterImage::setHeatPumpRequests(uint16_t requests) {
    if (xSemaphoreTake(_lock, LOCK_TIMEOUT_TICKS) == pdTRUE) {
        _input[registermap::HEAT_PUMP_REQUESTS_REGISTER] = requests;
        xSemaphoreGive(_lock);
    }
}

void RegisterImage::setTransportMode(uint16_t value) {
    if (xSemaphoreTake(_lock, LOCK_TIMEOUT_TICKS) == pdTRUE) {
        _transportMode = value;
        xSemaphoreGive(_lock);
    }
}

// ── derived block ─────────────────────────────────────────────────────────

void RegisterImage::refreshDerived(const RuleEngine& engine) {
    if (xSemaphoreTake(_lock, LOCK_TIMEOUT_TICKS) != pdTRUE) {
        return;
    }

    _input[registermap::RUNNING_RULES_MASK_REGISTER] = engine.getRunningRulesMask();
    _input[registermap::ENABLED_RULES_MASK_REGISTER] = engine.getEnabledRulesMask();
    for (uint16_t bit = 0; bit < registermap::RULE_COUNT; ++bit) {
        _input[registermap::RULE_STATE_BASE_REGISTER + bit] =
            static_cast<uint16_t>(engine.getRuleState(static_cast<uint8_t>(bit)));
    }
    _input[registermap::HOST_CMD_REJECT_REGISTER] = engine.getLastRejectedHostCommand();

    // 32-bit override mask: low half in 24, high half (system groups) in 27.
    const uint32_t overrideMask = _registry.getOverrideMask();
    _input[registermap::CONFIG_OVERRIDE_MASK_REGISTER] = static_cast<uint16_t>(overrideMask);
    _input[registermap::SYSTEM_OVERRIDE_MASK_REGISTER]  = static_cast<uint16_t>(overrideMask >> 16);
    _input[registermap::CONFIG_WRITE_STATUS_REGISTER]   = _registry.getLastWriteStatus();

    xSemaphoreGive(_lock);
}

// ── read model ────────────────────────────────────────────────────────────

uint16_t RegisterImage::readInput(uint16_t address) const {
    if (address >= registermap::INPUT_REGISTER_COUNT) {
        return 0;
    }
    uint16_t value = 0;
    if (xSemaphoreTake(_lock, LOCK_TIMEOUT_TICKS) == pdTRUE) {
        value = _input[address];
        xSemaphoreGive(_lock);
    }
    return value;
}

uint16_t RegisterImage::readHolding(uint16_t address) const {
    // Device id is synthesised (21 = 0, 22 = slave id), exactly as the RTU bank
    // re-asserts it on every frame.
    if (address == registermap::DEVICE_ID_REGISTER) {
        return 0;
    }
    if (address == registermap::DEVICE_ID_REGISTER + 1) {
        return _slaveId;
    }
    // The transport selector is a holding register owned by the RTU driver; the
    // image carries a mirror so a TCP read of 300 reports the real mode.
    if (address == registermap::TRANSPORT_SELECTOR_REG) {
        return _transportMode;
    }
    // Config block (200+) — returns 0 for any address that holds no parameter.
    return _registry.readRegister(address);
}

void RegisterImage::copyInputTo(uint16_t* destination, size_t count) const {
    if (destination == nullptr || count == 0) {
        return;
    }
    const size_t limit = (count < registermap::INPUT_REGISTER_COUNT)
                       ? count : registermap::INPUT_REGISTER_COUNT;
    if (xSemaphoreTake(_lock, LOCK_TIMEOUT_TICKS) != pdTRUE) {
        for (size_t index = 0; index < limit; ++index) {
            destination[index] = 0;
        }
        return;
    }
    for (size_t index = 0; index < limit; ++index) {
        destination[index] = _input[index];
    }
    xSemaphoreGive(_lock);
}

// ── helpers (caller holds _lock) ──────────────────────────────────────────

void RegisterImage::repackBoilerTemps() {
    const uint8_t setpoint = (_boilerSetpoint > registermap::BOILER_TEMP_MAX_CELSIUS)
                           ? static_cast<uint8_t>(registermap::BOILER_TEMP_MAX_CELSIUS)
                           : static_cast<uint8_t>(_boilerSetpoint);
    const uint8_t output   = (_boilerOutput > registermap::BOILER_TEMP_MAX_CELSIUS)
                           ? static_cast<uint8_t>(registermap::BOILER_TEMP_MAX_CELSIUS)
                           : static_cast<uint8_t>(_boilerOutput);

    const uint16_t packed = static_cast<uint16_t>((static_cast<uint16_t>(setpoint) << 8) | output);
    _input[registermap::BOILER_TEMPS_REGISTER] = packed;

    // Change-gated trace: one line per actual change, so the boiler link stays
    // observable without flooding the console on every command.
    if (packed != _lastBoilerTempsPacked) {
        _lastBoilerTempsPacked = packed;
        Log.traceln("[REG] reg %d = 0x%x (setpoint %d °C, given %d °C)",
                    registermap::BOILER_TEMPS_REGISTER, packed, setpoint, output);
    }
}

uint16_t RegisterImage::packTemperature(float temperature, TempReading status) {
    // register = status * 10000 + temperature * 10 (see communication_interface.md §1.1)
    const uint16_t rawTemp = static_cast<uint16_t>(temperature * 10) & 0x03FF;
    const uint16_t rawLed = static_cast<uint16_t>(status) * 10000;
    return static_cast<uint16_t>(rawTemp + rawLed);
}