#pragma once

#include <ModbusSerial.h>

#include "RuleEngine.h"
#include "SerialProtocol.h"
#include "TemperatureDisplay.h"
#include "TransportMode.h"

class ParameterRegistry;

// ───────────────────────────────────────────────────────────────────────────
//  ModbusDriver
//
//  Modbus RTU slave (address 77) as a SerialProtocol strategy.  It owns the
//  register map, the config/command decode and the Modbus register mutex —
//  and nothing else.  The UART belongs to SerialTransport, the task and the
//  transport-mode policy to SerialProtocolManager, the console to
//  ConsoleProtocol.
//
//  Holding register 300 is the transport selector.  The driver only *reports*
//  that a master wrote it (pendingSwitch()); who actually switches is the
//  manager's decision.
// ───────────────────────────────────────────────────────────────────────────

class ModbusDriver final : public ISerialProtocol {
    public:
        // Transport mode selector, a single holding register:
        //   0 = Modbus RTU (default)   1 = native serial console
        static constexpr uint16_t TRANSPORT_MODE_REG = 300;
        static constexpr uint16_t TRANSPORT_MODE_MODBUS = 0;
        static constexpr uint16_t TRANSPORT_MODE_SERIAL = 1;

        explicit ModbusDriver(Stream& port, uint8_t slaveId,
                              RuleEngine& ruleEngine,
                              ParameterRegistry& parameterRegistry) noexcept;
        ~ModbusDriver() = default;

        ModbusDriver() = delete;
        ModbusDriver(const ModbusDriver&) = delete;
        ModbusDriver(ModbusDriver&&) = delete;
        ModbusDriver& operator=(const ModbusDriver&) = delete;
        ModbusDriver& operator=(ModbusDriver&&) = delete;

        // Configure the Modbus timings and register the whole register map.  Call
        // after the UART exists (the initial config values are pushed into it).
        void begin(uint32_t baud);

        SerialProtocolId id() const override { return SerialProtocolId::Modbus; }

        // One UART data event: refresh the input bank, answer the master, apply any
        // config write and decode a command.  The ModbusSerial object owns the stream
        // reference, so the arguments are only here for interface symmetry.
        void onSerialData(Stream& in, Print& out) override;

        // A master wrote register 300 and the value differs from the last one the
        // manager acknowledged -> a switch is being requested.
        SerialProtocolId pendingSwitch() override;

        // Tell the driver which mode the port is actually in: register 300 is kept in
        // step (so a master reads the truth) and the acknowledged value is remembered.
        void setTransportMode(TransportMode mode);

        // ── Read-only view of the register bank, for a second transport ──────────
        // Modbus TCP serves the *same* registers the RTU path holds, so nothing is
        // duplicated.  All three are lock-guarded and safe to call from another task.
        //
        // The input bank is normally refreshed when an RTU frame arrives; a TCP-only
        // client would therefore read stale masks, so refreshInputRegisters() is
        // provided (and called by the TCP server before an input read).
        void refreshInputRegisters();
        uint16_t readInputRegister(uint16_t address);
        uint16_t readHoldingRegister(uint16_t address);

        void onNewTankTopTemperature(float temperatureReading, TempReading ledStatus);
        void onNewTankBottomTemperature(float temperatureReading, TempReading ledStatus);
        void onBoilerStatusChanged(float outputTemp, bool relayOn);
        void onBoilerTemperatures(uint16_t setpointCelsius, uint16_t outputCelsius);
        void onObservabilityData(uint16_t heatingProgress, uint16_t heatPumpRequests);

    private:
        static constexpr size_t MAX_CONFIG_PARAMETERS = 32;

        // Republish the derived part of the input bank (rule masks, per-rule state,
        // override masks, device id) from the engine/registry.  Caller holds _dataLock.
        void refreshInputBank();

        void syncConfigRegisters();
        uint16_t packData(float temperatureReading, TempReading ledStatus) const;

        ModbusSerial _serialPort;
        SemaphoreHandle_t _dataLock;
        RuleEngine& _ruleEngine;
        ParameterRegistry& _parameterRegistry;

        // Last value this driver pushed into register 300 and considered settled.
        uint16_t _lastTransportModeRegister = TRANSPORT_MODE_MODBUS;

        // Last value this driver pushed into each config register; tells a master write
        // apart from an internal registry change (e.g. CMD_CLEAR_CONFIG).
        uint16_t _lastConfigHw[MAX_CONFIG_PARAMETERS] = {};

        // Last packed word written to the boiler status register (3).  Used only to keep the
        // change-gated trace sparse; 0xFFFF so the first (boot) value always gets logged.
        uint16_t _lastBoilerTemps = 0xFFFF;
};
