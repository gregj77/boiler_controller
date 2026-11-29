#pragma once

#include <Arduino.h>
#include <Preferences.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>

// ───────────────────────────────────────────────────────────────────────────
//  Typed configuration structs (one per rule / config group).
//  Values are the *effective* settings: compiled default unless overridden.
// ───────────────────────────────────────────────────────────────────────────

struct MinTempParams {
    uint8_t triggerTemp;   // °C  [35..99]
    uint8_t targetTemp;    // °C  [45..99], must be > triggerTemp
};

struct HighProdParams {
    uint8_t  maxTemp;        // °C   [58..99]
    uint8_t  minRunTime;     // min  [30..255]
    uint8_t  confirmTime;    // min  [5..255]
    uint8_t  watchdogTime;   // min  [3..255]
    int16_t  pvThreshold;    // W    [-10000..10000]
    uint16_t importLimit;    // W    [0..10000]
};

struct LowTempBoostParams {
    uint8_t triggerTemp;   // °C  [20..99]
    uint8_t targetTemp;    // °C  [20..99], must be > triggerTemp
};

struct DisplayParams {
    uint8_t topLowMed;     // °C  [35..99]
    uint8_t topMedHigh;    // °C  [55..99], must be > topLowMed
    uint8_t botLowMed;     // °C  [25..99]
    uint8_t botMedHigh;    // °C  [35..99], must be > botLowMed
};

struct BoilerControlParams {
    uint8_t sensorTimeout;      // min [15..255]
    uint8_t efficiencyTimeout;  // min [30..255]
};

// Bit positions of the rule IDs used by the registry addressing scheme.
namespace ParameterBit {
    constexpr uint16_t MIN_TEMP       = 0;
    constexpr uint16_t HIGH_PROD      = 1;
    constexpr uint16_t LOW_TEMP_BOOST = 4;
    constexpr uint16_t SYSTEM         = 5;   // pseudo rule: display config
    constexpr uint16_t BOILER_CONTROL = 15;

    constexpr uint16_t SYSTEM_RULE_ID = (1 << SYSTEM);   // 32
}

// ───────────────────────────────────────────────────────────────────────────
//  ParameterRegistry
//  Holds compiled defaults + NVS-persisted overrides, grouped by rule.
//  All public accessors are thread safe (guarded by an internal mutex).
// ───────────────────────────────────────────────────────────────────────────

class ParameterRegistry final {
    public:
        ParameterRegistry() noexcept;
        ~ParameterRegistry();

        // Load persisted overrides from NVS. Call once during setup.
        void begin();

        // Typed access – returns an immutable snapshot (thread safe).
        // The explicit specialisations are declared at namespace scope below.
        template<typename T> T getConfig(uint16_t ruleId) const;

        // Modbus register I/O.
        bool     writeRegister(uint16_t address, uint16_t value);   // false → NACK
        uint16_t readRegister(uint16_t address) const;

        // Override tracking / status.
        uint16_t getOverrideMask() const;
        uint16_t getLastWriteStatus() const;      // 0x0000 = last write OK, 0xFFFF = rejected
        void     clearOverrides(uint16_t ruleMask);

        // Descriptor enumeration (used by ModbusDriver to register/sync).
        size_t   getParameterCount() const { return DESCRIPTOR_COUNT; }
        uint16_t getParameterAddress(size_t index) const { return DESCRIPTORS[index].address; }

        ParameterRegistry(const ParameterRegistry&) = delete;
        ParameterRegistry(ParameterRegistry&&) = delete;
        ParameterRegistry& operator=(const ParameterRegistry&) = delete;
        ParameterRegistry& operator=(ParameterRegistry&&) = delete;

    private:
        struct ParameterDescriptor {
            uint16_t    address;
            uint16_t    bitpos;
            uint8_t     offset;
            int32_t     defaultValue;
            int32_t     minValue;
            int32_t     maxValue;
            bool        isSigned;
            const char* name;
        };

        static constexpr size_t   DESCRIPTOR_COUNT = 16;
        static const ParameterDescriptor DESCRIPTORS[DESCRIPTOR_COUNT];
        static constexpr const char* NVS_NAMESPACE = "boiler_cfg";

        int  findDescriptor(uint16_t address) const;
        bool validatePairs(int paramIndex, int32_t prospectiveValue) const;
        void recomputeOverrideMask();
        void persist(size_t index);
        void erasePersisted(size_t index);
        void setStatus(bool accepted);

        mutable SemaphoreHandle_t _lock;
        Preferences _prefs;
        int32_t     _values[DESCRIPTOR_COUNT];
        bool        _overridden[DESCRIPTOR_COUNT];
        uint16_t    _overrideMask;
        uint16_t    _lastWriteStatus;
        bool        _nvsReady;
};

// Explicit specialisations (definitions live in ParameterRegistry.cpp).
template<> MinTempParams       ParameterRegistry::getConfig<MinTempParams>(uint16_t ruleId) const;
template<> HighProdParams      ParameterRegistry::getConfig<HighProdParams>(uint16_t ruleId) const;
template<> LowTempBoostParams  ParameterRegistry::getConfig<LowTempBoostParams>(uint16_t ruleId) const;
template<> DisplayParams       ParameterRegistry::getConfig<DisplayParams>(uint16_t ruleId) const;
template<> BoilerControlParams ParameterRegistry::getConfig<BoilerControlParams>(uint16_t ruleId) const;
