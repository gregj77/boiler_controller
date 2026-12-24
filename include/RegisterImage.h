#pragma once

#include <Arduino.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>

#include "RegisterMap.h"
#include "TemperatureDisplay.h"   // TempReading (packed into the status registers)

class ParameterRegistry;
class RuleEngine;

// ───────────────────────────────────────────────────────────────────────────
//  RegisterImage
//
//  The canonical, thread-safe **read model** of the device: the input register
//  bank (0..27) plus the telemetry that feeds it.  Both transports read from
//  here — the RTU driver mirrors it into its ModbusSerial bank before answering
//  and ModbusTcpServer serves FC 04 straight from it — so the register image is
//  no longer owned by (or reachable only through) the RTU driver.
//
//  It does NOT own writes: holding-register writes (config block, commands,
//  transport selector) stay with ModbusDriver.  Configuration reads are
//  delegated to ParameterRegistry, which already holds the authoritative values
//  and is thread-safe itself.
//
//  Locking: every accessor takes _lock (50 ms grace, like the old driver).  The
//  lock order is always image → registry; nobody holds the registry lock and
//  then asks for the image, so there is no inversion.
// ───────────────────────────────────────────────────────────────────────────

class RegisterImage final {
    public:
        RegisterImage(const ParameterRegistry& registry, uint8_t slaveId) noexcept;
        ~RegisterImage();

        RegisterImage(const RegisterImage&) = delete;
        RegisterImage(RegisterImage&&) = delete;
        RegisterImage& operator=(const RegisterImage&) = delete;
        RegisterImage& operator=(RegisterImage&&) = delete;

        // ── telemetry: pushed by the application as readings arrive ──────────
        void setTopTemperature(float temperature, TempReading status);
        void setBottomTemperature(float temperature, TempReading status);
        void setBoilerRelay(bool on);
        // Setpoint and given-to-boiler temperature are stored separately and
        // packed into register 3 (high byte | low byte) on every change.
        void setBoilerSetpoint(uint16_t celsius);
        void setBoilerOutput(uint16_t celsius);
        void setHeatingProgress(uint16_t progress);
        void setHeatPumpRequests(uint16_t requests);

        // Mirror of the RTU/console selector (holding register 300), kept by the
        // driver that owns that register, so a TCP read of 300 tells the truth.
        void setTransportMode(uint16_t value);

        // ── derived block: rule masks/states and registry status (6..27) ─────
        // Reads the engine's derived view and the registry's override state.
        void refreshDerived(const RuleEngine& engine);

        // ── read model, for any transport ────────────────────────────────────
        // Input register 0..27; out-of-range reads return 0.
        uint16_t readInput(uint16_t address) const;
        // Holding register: the config block comes from the registry, the device
        // id is synthesised, everything else reads 0.
        uint16_t readHolding(uint16_t address) const;
        // Copy up to `count` input registers (0..count-1) into `destination`.
        // Used by the RTU driver to refresh its ModbusSerial bank in one lock.
        void copyInputTo(uint16_t* destination, size_t count) const;

        uint8_t slaveId() const noexcept { return _slaveId; }

    private:
        // Helpers assume the caller already holds _lock.
        void repackBoilerTemps();
        static uint16_t packTemperature(float temperature, TempReading status);

        const ParameterRegistry& _registry;
        const uint8_t _slaveId;
        mutable SemaphoreHandle_t _lock;
        uint16_t _input[registermap::INPUT_REGISTER_COUNT];
        uint16_t _boilerSetpoint;
        uint16_t _boilerOutput;
        uint16_t _transportMode;
        uint16_t _lastBoilerTempsPacked;
};