#include <Arduino.h>
#include <ArduinoLog.h>
#include "ModbusDriver.h"
#include "ParameterRegistry.h"

#define TOP_TANK_TEMP_REGISTER 0
#define BOTTOM_TANK_TEMP_REGISTER 1
#define BOILER_RELAY_REGISTER 2
#define BOILER_TEMPS_REGISTER 3
#define BOILER_PROGRESS_REGISTER 4
#define HEAT_PUMP_REQUESTS_REGISTER 5
#define RUNNING_RULES_MASK_REGISTER 6
#define ENABLED_RULES_MASK_REGISTER 7
#define RULE_STATE_BASE_REGISTER 8
#define RULE_COUNT 16
#define DEVICE_ID_REGISTER 21
#define CONFIG_OVERRIDE_MASK_REGISTER 24
#define CONFIG_WRITE_STATUS_REGISTER 25
#define HOST_CMD_REJECT_REGISTER 26
#define SYSTEM_OVERRIDE_MASK_REGISTER 27

#define CMD_TYPE_REG 1000
#define CMD_LOW_REG  1001
#define CMD_HIGH_REG 1002

ModbusDriver::ModbusDriver(Stream& port, uint8_t slaveId, RuleEngine& ruleEngine,
                           ParameterRegistry& parameterRegistry) noexcept
: _serialPort(port, slaveId)
, _dataLock(xSemaphoreCreateMutex())
, _ruleEngine(ruleEngine)
, _parameterRegistry(parameterRegistry) {}

void ModbusDriver::begin(uint32_t baud) {
    // Modbus RTU frame timing (t1.5 / t3.5).  The UART itself — pins, baud, the
    // RS485 half-duplex driver-enable and the event queue — belongs to
    // SerialTransport.
    _serialPort.config(baud);

    _serialPort.addIreg(TOP_TANK_TEMP_REGISTER);
    _serialPort.addIreg(BOTTOM_TANK_TEMP_REGISTER);
    _serialPort.addIreg(BOILER_RELAY_REGISTER);
    _serialPort.addIreg(BOILER_TEMPS_REGISTER);
    _serialPort.addIreg(RUNNING_RULES_MASK_REGISTER);
    _serialPort.addIreg(BOILER_PROGRESS_REGISTER);
    _serialPort.addIreg(HEAT_PUMP_REQUESTS_REGISTER);
    _serialPort.addIreg(ENABLED_RULES_MASK_REGISTER);
    _serialPort.addIreg(CONFIG_OVERRIDE_MASK_REGISTER);
    _serialPort.addIreg(CONFIG_WRITE_STATUS_REGISTER);

    // Per-rule lifecycle state: one input register per rule bit (8 + bitpos),
    // kept right after the two rule masks so 6..23 is a single-request rule block.
    for (uint8_t bit = 0; bit < RULE_COUNT; ++bit) {
        _serialPort.addIreg(RULE_STATE_BASE_REGISTER + bit, 0);
    }

    // Last host command rejected by the audience check (0 = none).
    _serialPort.addIreg(HOST_CMD_REJECT_REGISTER, 0);

    // Config-override mask, upper half (system / pseudo-rule groups, bits 16..31).
    _serialPort.addIreg(SYSTEM_OVERRIDE_MASK_REGISTER, 0);

    // Config holding registers (parameter registry block, address 200+)
    for (size_t i = 0; i < _parameterRegistry.getParameterCount(); ++i) {
        const uint16_t addr = _parameterRegistry.getParameterAddress(i);
        const uint16_t initialValue = _parameterRegistry.readRegister(addr);
        _serialPort.addHreg(addr, initialValue);
        _lastConfigHw[i] = initialValue;
    }

    _serialPort.addHreg(DEVICE_ID_REGISTER, 0);
    _serialPort.addHreg(DEVICE_ID_REGISTER + 1, _serialPort.getSlaveId());

    _serialPort.addHreg(CMD_TYPE_REG);
    _serialPort.addHreg(CMD_LOW_REG);
    _serialPort.addHreg(CMD_HIGH_REG);

    // Transport selector: 0 = Modbus RTU, 1 = native serial console.  The manager
    // keeps the live value in step through setTransportMode().
    _serialPort.addHreg(TRANSPORT_MODE_REG, TRANSPORT_MODE_MODBUS);

    // One line that pins the input-bank layout to the compiled constants, so a master (or the
    // boot log) can verify the map without guessing.
    Log.noticeln("[MODBUS] Slave %d | input: status 0-3, counters %d-%d, rule block %d-%d "
                 "(running %d, enabled %d, state %d+bit), config/cmd %d-%d, transport %d",
                 _serialPort.getSlaveId(),
                 BOILER_PROGRESS_REGISTER, HEAT_PUMP_REQUESTS_REGISTER,
                 RUNNING_RULES_MASK_REGISTER, RULE_STATE_BASE_REGISTER + RULE_COUNT - 1,
                 RUNNING_RULES_MASK_REGISTER, ENABLED_RULES_MASK_REGISTER, RULE_STATE_BASE_REGISTER,
                 CONFIG_OVERRIDE_MASK_REGISTER, SYSTEM_OVERRIDE_MASK_REGISTER,
                 TRANSPORT_MODE_REG);
}

void ModbusDriver::onSerialData(Stream& in, Print& out) {
    // The ModbusSerial object holds the same Stream, so these arguments are only
    // here to satisfy the ISerialProtocol contract.
    (void)in;
    (void)out;

    if (xSemaphoreTake(_dataLock, pdMS_TO_TICKS(50)) != pdTRUE) {
        return;
    }

    Command cmd;

    refreshInputBank();

    // Push registry-side changes into the registers before answering, so a
    // read never returns a stale value after e.g. CMD_CLEAR_CONFIG.
    syncConfigRegisters();

    _serialPort.task();

    // Validate/apply any holding register written by the Modbus master.  A write to
    // the transport selector (register 300) is *not* acted on here: the manager
    // applies it after this call returns, so the acknowledgement for that write is
    // already on the wire.  The driver only reports the request (pendingSwitch()).
    syncConfigRegisters();

    uint16_t id = _serialPort.Hreg(CMD_TYPE_REG);
    if (id != 0) {
        cmd.id = id;
        uint16_t low = _serialPort.Hreg(CMD_LOW_REG);
        uint16_t high = _serialPort.Hreg(CMD_HIGH_REG);
        cmd.data = static_cast<int32_t>((static_cast<uint32_t>(high) << 16) | low);

        Log.traceln("[MODBUS] Received command: ID=%d, Data=%d", id, cmd.data);

        // Reset command registers after processing
        _serialPort.Hreg(CMD_TYPE_REG, 0);
        _serialPort.Hreg(CMD_LOW_REG, 0);
        _serialPort.Hreg(CMD_HIGH_REG, 0);

        _ruleEngine.dispatchHostCommand(cmd);
    }

    xSemaphoreGive(_dataLock);
}

SerialProtocolId ModbusDriver::pendingSwitch() {
    const uint16_t value = _serialPort.Hreg(TRANSPORT_MODE_REG);
    if (value == _lastTransportModeRegister) {
        return SerialProtocolId::None;
    }
    return (value == TRANSPORT_MODE_SERIAL) ? SerialProtocolId::Console
                                            : SerialProtocolId::Modbus;
}

void ModbusDriver::setTransportMode(TransportMode mode) {
    const uint16_t value = (mode == TransportMode::Serial) ? TRANSPORT_MODE_SERIAL
                                                           : TRANSPORT_MODE_MODBUS;
    if (xSemaphoreTake(_dataLock, pdMS_TO_TICKS(50)) == pdTRUE) {
        _serialPort.Hreg(TRANSPORT_MODE_REG, value);
        _lastTransportModeRegister = value;
        xSemaphoreGive(_dataLock);
    }
}

void ModbusDriver::refreshInputBank() {
    _serialPort.Ireg(RUNNING_RULES_MASK_REGISTER, _ruleEngine.getRunningRulesMask());
    _serialPort.Ireg(ENABLED_RULES_MASK_REGISTER, _ruleEngine.getEnabledRulesMask());
    for (uint8_t bit = 0; bit < RULE_COUNT; ++bit) {
        _serialPort.Ireg(RULE_STATE_BASE_REGISTER + bit,
                         static_cast<uint16_t>(_ruleEngine.getRuleState(bit)));
    }
    _serialPort.Ireg(HOST_CMD_REJECT_REGISTER, _ruleEngine.getLastRejectedHostCommand());
    _serialPort.Ireg(CONFIG_OVERRIDE_MASK_REGISTER,
                     static_cast<uint16_t>(_parameterRegistry.getOverrideMask()));
    _serialPort.Ireg(SYSTEM_OVERRIDE_MASK_REGISTER,
                     static_cast<uint16_t>(_parameterRegistry.getOverrideMask() >> 16));
    _serialPort.Ireg(CONFIG_WRITE_STATUS_REGISTER, _parameterRegistry.getLastWriteStatus());
    // fix device id to always contain slave id
    _serialPort.Hreg(DEVICE_ID_REGISTER, 0);
    _serialPort.Hreg(DEVICE_ID_REGISTER + 1, _serialPort.getSlaveId());
}

void ModbusDriver::refreshInputRegisters() {
    if (xSemaphoreTake(_dataLock, pdMS_TO_TICKS(50)) == pdTRUE) {
        refreshInputBank();
        xSemaphoreGive(_dataLock);
    }
}

uint16_t ModbusDriver::readInputRegister(uint16_t address) {
    uint16_t value = 0;
    if (xSemaphoreTake(_dataLock, pdMS_TO_TICKS(50)) == pdTRUE) {
        value = _serialPort.Ireg(address);
        xSemaphoreGive(_dataLock);
    }
    return value;
}

uint16_t ModbusDriver::readHoldingRegister(uint16_t address) {
    uint16_t value = 0;
    if (xSemaphoreTake(_dataLock, pdMS_TO_TICKS(50)) == pdTRUE) {
        value = _serialPort.Hreg(address);
        xSemaphoreGive(_dataLock);
    }
    return value;
}

void ModbusDriver::onNewTankTopTemperature(float temperatureReading, TempReading ledStatus) {
    uint16_t data = packData(temperatureReading, ledStatus);

    if (xSemaphoreTake(_dataLock, pdMS_TO_TICKS(50)) == pdTRUE) {
        _serialPort.Ireg(TOP_TANK_TEMP_REGISTER, data);
        xSemaphoreGive(_dataLock);
    }
}

void ModbusDriver::onNewTankBottomTemperature(float temperatureReading, TempReading ledStatus) {
    uint16_t data = packData(temperatureReading, ledStatus);
    if (xSemaphoreTake(_dataLock, pdMS_TO_TICKS(50)) == pdTRUE) {
        _serialPort.Ireg(BOTTOM_TANK_TEMP_REGISTER, data);
        xSemaphoreGive(_dataLock);
    }
}

void ModbusDriver::onBoilerStatusChanged(float outputTemp, bool relayOn) {
    Log.verboseln("[MODBUS] Boiler status: relay %s, output %F °C", relayOn ? "ON" : "OFF", outputTemp);
    if (xSemaphoreTake(_dataLock, pdMS_TO_TICKS(50)) == pdTRUE) {
        _serialPort.Ireg(BOILER_RELAY_REGISTER, relayOn ? 1 : 0);
        xSemaphoreGive(_dataLock);
    }
}

void ModbusDriver::onBoilerTemperatures(uint16_t setpointCelsius, uint16_t outputCelsius) {
    // reg3 packs two whole °C values in one 16-bit register: high byte = setpoint,
    // low byte = temperature fed to the (gas) boiler. Clamp to the byte range.
    const uint8_t setpoint = (setpointCelsius > 100) ? 100 : static_cast<uint8_t>(setpointCelsius);
    const uint8_t output   = (outputCelsius   > 100) ? 100 : static_cast<uint8_t>(outputCelsius);
    const uint16_t data = static_cast<uint16_t>((static_cast<uint16_t>(setpoint) << 8) | output);
    // Change-gated trace: one line per actual change, so the boiler link stays observable at the
    // default TRACE level without flooding the console (this runs on every main-loop iteration).
    if (data != _lastBoilerTemps) {
        _lastBoilerTemps = data;
        Log.traceln("[MODBUS] reg %d = 0x%x (setpoint %d °C, given %d °C)",
                    BOILER_TEMPS_REGISTER, data, setpoint, output);
    }
    _serialPort.Ireg(BOILER_TEMPS_REGISTER, data);
}

uint16_t ModbusDriver::packData(float temperatureReading, TempReading ledStatus) const {
    uint16_t rawTemp = static_cast<uint16_t>(temperatureReading * 10) & 0x03FF;
    uint16_t rawLed = static_cast<uint16_t>(ledStatus) * 10000;

    return rawTemp + rawLed;
}

void ModbusDriver::onObservabilityData(uint16_t heatingProgress, uint16_t heatPumpRequests) {
    _serialPort.Ireg(BOILER_PROGRESS_REGISTER, heatingProgress);
    _serialPort.Ireg(HEAT_PUMP_REQUESTS_REGISTER, heatPumpRequests);
}

void ModbusDriver::syncConfigRegisters() {
    const size_t count = _parameterRegistry.getParameterCount();
    for (size_t i = 0; i < count && i < MAX_CONFIG_PARAMETERS; ++i) {
        const uint16_t addr = _parameterRegistry.getParameterAddress(i);
        const uint16_t hwValue = _serialPort.Hreg(addr);
        const uint16_t swValue = _parameterRegistry.readRegister(addr);

        // A master write is hw != our last pushed value; comparing against the software
        // value would misread an internal change (e.g. CMD_CLEAR_CONFIG) as a master write.
        if (hwValue != _lastConfigHw[i]) {
            if (_parameterRegistry.writeRegister(addr, hwValue)) {
                _lastConfigHw[i] = hwValue;            // accepted
            } else {
                _serialPort.Hreg(addr, swValue);       // rejected -> restore authoritative value
                _lastConfigHw[i] = swValue;
            }
            continue;
        }

        // No master write: keep the register in step with the registry.
        if (hwValue != swValue) {
            _serialPort.Hreg(addr, swValue);
            _lastConfigHw[i] = swValue;
        }
    }
}
