#include <Arduino.h>
#include <ArduinoLog.h>
#include "ModbusDriver.h"
#include "ParameterRegistry.h"
#include "RegisterImage.h"

// The address constants live in RegisterMap.h; pull them into this translation
// unit so the registration/refresh code reads exactly as before.
using namespace registermap;

ModbusDriver::ModbusDriver(Stream& port, uint8_t slaveId, RuleEngine& ruleEngine,
                           ParameterRegistry& parameterRegistry,
                           RegisterImage& registerImage) noexcept
: _serialPort(port, slaveId)
, _dataLock(xSemaphoreCreateMutex())
, _ruleEngine(ruleEngine)
, _parameterRegistry(parameterRegistry)
, _image(registerImage) {}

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

    // Pull the derived block from the engine/registry, then mirror the shared
    // image into the ModbusSerial bank before answering.
    _image.refreshDerived(_ruleEngine);
    publishInputBank();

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
    // Keep the shared read model in step, so a TCP client reading holding register
    // 300 sees the mode the RTU master (or the console) selected.
    _image.setTransportMode(value);
}

void ModbusDriver::publishInputBank() {
    // One lock, one copy: the RTU bank *is* the shared image, mirrored.
    uint16_t bank[registermap::INPUT_REGISTER_COUNT];
    _image.copyInputTo(bank, registermap::INPUT_REGISTER_COUNT);
    for (uint16_t address = 0; address < registermap::INPUT_REGISTER_COUNT; ++address) {
        _serialPort.Ireg(address, bank[address]);
    }

    // Device id is holding and is re-asserted every frame (a master could write it).
    _serialPort.Hreg(DEVICE_ID_REGISTER, 0);
    _serialPort.Hreg(DEVICE_ID_REGISTER + 1, _serialPort.getSlaveId());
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
