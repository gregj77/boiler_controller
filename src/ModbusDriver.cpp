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
#define CONFIG_OVERRIDE_MASK_REGISTER 24
#define CONFIG_WRITE_STATUS_REGISTER 25
#define RULE_COUNT 16
#define HOST_CMD_REJECT_REGISTER 26
#define SYSTEM_OVERRIDE_MASK_REGISTER 27
#define DEVICE_ID_REGISTER 21

#define CMD_TYPE_REG 1000
#define CMD_HIGH_REG 1001
#define CMD_LOW_REG  1002

ModbusDriver::ModbusDriver(uint8_t slaveId, RuleEngine& ruleEngine, ParameterRegistry& parameterRegistry) noexcept
: _serialPort(Serial2, slaveId)
, _dataLock(xSemaphoreCreateMutex())
, _ruleEngine(ruleEngine)
, _parameterRegistry(parameterRegistry) {}

void ModbusDriver::initializeTaskLoop() {
    if (_isInitialized) {
        return;
    }

    _isInitialized = true;

    Serial2.begin(BAUD_RATE, SERIAL_8N1, RX_PIN, TX_PIN);
    _serialPort.config(BAUD_RATE);
    uart_driver_delete(UART_PORT);
    uart_config_t uart_config = {
        .baud_rate = BAUD_RATE,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_XTAL,
    };
    uart_driver_install(UART_PORT, 1024, 0, 20, &_serialQueue, 0);
    uart_param_config(UART_PORT, &uart_config);
    uart_set_pin(UART_PORT, TX_PIN, RX_PIN, DIR_PIN, UART_PIN_NO_CHANGE);
    uart_set_mode(UART_PORT, UART_MODE_RS485_HALF_DUPLEX);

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

    // One line that pins the input-bank layout to the compiled constants, so a master (or the
    // boot log) can verify the map without guessing.
    Log.noticeln("[MODBUS] Slave %d | input: status 0-3, counters %d-%d, rule block %d-%d "
                 "(running %d, enabled %d, state %d+bit), config/cmd %d-%d",
                 _serialPort.getSlaveId(),
                 BOILER_PROGRESS_REGISTER, HEAT_PUMP_REQUESTS_REGISTER,
                 RUNNING_RULES_MASK_REGISTER, RULE_STATE_BASE_REGISTER + RULE_COUNT - 1,
                 RUNNING_RULES_MASK_REGISTER, ENABLED_RULES_MASK_REGISTER, RULE_STATE_BASE_REGISTER,
                 CONFIG_OVERRIDE_MASK_REGISTER, SYSTEM_OVERRIDE_MASK_REGISTER);

    xTaskCreate([](void *ptr) {
        static_cast<ModbusDriver*>(ptr)->onSerialDataReceived();
    }, "ModbusTask", 5120, this, 10, NULL);
}

void ModbusDriver::onSerialDataReceived() {
    uart_event_t event;
    Command cmd;
    while (true) {
        // Czekaj na zdarzenie z kolejki UART (odpowiednik przerwania)
        if (xQueueReceive(_serialQueue, static_cast<void*>(&event), portMAX_DELAY)) {
            if (event.type == UART_DATA) {
                if (xSemaphoreTake(_dataLock, pdMS_TO_TICKS(50)) == pdTRUE) {                      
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

                    // Push registry-side changes into the registers before answering, so a
                    // read never returns a stale value after e.g. CMD_CLEAR_CONFIG.
                    syncConfigRegisters();

                    _serialPort.task();

                    // Validate/apply any holding register written by the Modbus master.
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
            } else if (event.type == UART_FIFO_OVF || event.type == UART_BUFFER_FULL) {
                uart_flush_input(UART_PORT);
                xQueueReset(_serialQueue);
            }
        }
    }
}

void ModbusDriver::onNewTankTopTemperature(float temperatureReading, TempReading ledStatus ) {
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