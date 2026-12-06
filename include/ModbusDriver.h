#pragma once

#include <ModbusSerial.h>
#include <driver/uart.h>
#include "TemperatureDisplay.h"
#include "RuleEngine.h"

class ParameterRegistry;

class ModbusDriver final {
    private:
        static constexpr uint8_t RX_PIN = 16;
        static constexpr uint8_t TX_PIN = 17;
        static constexpr uint8_t DIR_PIN = 18;
        static constexpr uint8_t UART_PORT = UART_NUM_2;
        static constexpr uint16_t BAUD_RATE = 9600;
        static constexpr size_t MAX_CONFIG_PARAMETERS = 32;

        ModbusSerial _serialPort;
        QueueHandle_t _serialQueue;
        SemaphoreHandle_t _dataLock;
        bool _isInitialized = false;
        RuleEngine& _ruleEngine;
        ParameterRegistry& _parameterRegistry;

        // Last value this driver pushed into each config register; tells a master write
        // apart from an internal registry change (e.g. CMD_CLEAR_CONFIG).
        uint16_t _lastConfigHw[MAX_CONFIG_PARAMETERS] = {};

        // Last packed word written to the boiler status register (3).  Used only to keep the
        // change-gated trace sparse; 0xFFFF so the first (boot) value always gets logged.
        uint16_t _lastBoilerTemps = 0xFFFF;

    public:
        explicit ModbusDriver(uint8_t slaveId, RuleEngine& ruleEngine, ParameterRegistry& parameterRegistry) noexcept;
        ModbusDriver() = delete;
        ModbusDriver(const ModbusDriver&) = delete;
        ModbusDriver(ModbusDriver&&) = delete;
        ModbusDriver& operator=(const ModbusDriver&) = delete;
        ModbusDriver& operator=(ModbusDriver&&) = delete;

        void onNewTankTopTemperature(float temperatureReading, TempReading ledStatus);
        void onNewTankBottomTemperature(float temperatureReading, TempReading ledStatus);
        void onBoilerStatusChanged(float outputTemp, bool relayOn); 
        void onBoilerTemperatures(uint16_t setpointCelsius, uint16_t outputCelsius);
        void onObservabilityData(uint16_t heatingProgress, uint16_t heatPumpRequests);

        void initializeTaskLoop();

    private:
        void onSerialDataReceived();
        void syncConfigRegisters();
        uint16_t packData(float temperatureReading, TempReading ledStatus) const;
};