#include <Arduino.h>
#include <ArduinoLog.h>
#include "ModbusDriver.h"
#include "ParameterRegistry.h"

#define TOP_TANK_TEMP_REGISTER 0
#define BOTTOM_TANK_TEMP_REGISTER 1
#define BOILER_CONTROL_REGISTER 2 
#define ACTIVE_RULES_MASK_REGISTER 3
#define BOILER_PROGRESS_REGISTER 4
#define HEAT_PUMP_REQUESTS_REGISTER 5
#define ENABLED_RULES_MASK_REGISTER 6
#define CONFIG_OVERRIDE_MASK_REGISTER 7
#define CONFIG_WRITE_STATUS_REGISTER 8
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
    _serialPort.addIreg(BOILER_CONTROL_REGISTER); 
    _serialPort.addIreg(ACTIVE_RULES_MASK_REGISTER); 
    _serialPort.addIreg(BOILER_PROGRESS_REGISTER);
    _serialPort.addIreg(HEAT_PUMP_REQUESTS_REGISTER);
    _serialPort.addIreg(ENABLED_RULES_MASK_REGISTER);
    _serialPort.addIreg(CONFIG_OVERRIDE_MASK_REGISTER);
    _serialPort.addIreg(CONFIG_WRITE_STATUS_REGISTER);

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
                    _serialPort.Ireg(ACTIVE_RULES_MASK_REGISTER, _ruleEngine.getActiveRulesMask());
                    _serialPort.Ireg(ENABLED_RULES_MASK_REGISTER, _ruleEngine.getEnabledRulesMask());
                    _serialPort.Ireg(CONFIG_OVERRIDE_MASK_REGISTER, _parameterRegistry.getOverrideMask());
                    _serialPort.Ireg(CONFIG_WRITE_STATUS_REGISTER, _parameterRegistry.getLastWriteStatus());
                    // fix device id to always contain slave id
                    _serialPort.Hreg(DEVICE_ID_REGISTER, 0);
                    _serialPort.Hreg(DEVICE_ID_REGISTER + 1, _serialPort.getSlaveId());

                    // Push any registry-side change (e.g. CMD_CLEAR_CONFIG reverting values
                    // to their defaults) into the holding registers *before* answering the
                    // incoming request, so a read never returns a stale register value.
                    syncConfigRegisters();

                    _serialPort.task();

                    // Validate / apply any holding register written by the Modbus master.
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

                        _ruleEngine.dispatchCommand(cmd);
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
    uint16_t data = packBoilerData(outputTemp, relayOn);
    if (xSemaphoreTake(_dataLock, pdMS_TO_TICKS(50)) == pdTRUE) {
        _serialPort.Ireg(BOILER_CONTROL_REGISTER, data);
        xSemaphoreGive(_dataLock);
    }
}

uint16_t ModbusDriver::packData(float temperatureReading, TempReading ledStatus) const {
    uint16_t rawTemp = static_cast<uint16_t>(temperatureReading * 10) & 0x03FF;
    uint16_t rawLed = static_cast<uint16_t>(ledStatus) * 10000;

    return rawTemp + rawLed;
}

uint16_t ModbusDriver::packBoilerData(float outputTemp, bool relayOn) const {
    uint16_t rawTemp = static_cast<uint16_t>(outputTemp * 10) & 0x03FF; 
    uint16_t rawRelay = relayOn ? 10000 : 0;  

    return rawTemp + rawRelay;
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

        // A Modbus master write is detected by comparing the holding register against
        // the value *we* last pushed there, not against the software value.  Comparing
        // against the software value would mistake an internal change (for example
        // CMD_CLEAR_CONFIG reverting parameters to their defaults) for a master write
        // and silently re-apply the stale register contents, undoing the reset.
        if (hwValue != _lastConfigHw[i]) {
            if (_parameterRegistry.writeRegister(addr, hwValue)) {
                _lastConfigHw[i] = hwValue;            // accepted -> remember new value
            } else {
                _serialPort.Hreg(addr, swValue);       // rejected -> restore authoritative value
                _lastConfigHw[i] = swValue;
            }
            continue;
        }

        // No master write: keep the holding register in step with the registry.  This
        // covers CMD_CLEAR_CONFIG and any other internal registry change.
        if (hwValue != swValue) {
            _serialPort.Hreg(addr, swValue);
            _lastConfigHw[i] = swValue;
        }
    }
}