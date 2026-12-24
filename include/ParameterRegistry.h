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
    uint8_t triggerTemp;   // °C  [20..99]
    uint8_t targetTemp;    // °C  [25..99], must be > triggerTemp
};

struct HighProdParams {
    uint8_t  maxTemp;        // °C   [35..99]
    uint8_t  minRunTime;     // min  [30..255]
    uint8_t  confirmTime;    // min  [5..255]
    uint8_t  watchdogTime;   // min  [3..255]
    int16_t  pvThreshold;    // W    [-10000..10000]
    int16_t  importLimit;    // W    [-10000..10000]
};

struct HotWaterBoostParams {
    uint8_t targetTemp;    // °C  [25..89] boiler request and completion threshold
};

struct LowTempBoostParams {
    uint8_t triggerTemp;   // °C  [20..88]
    uint8_t targetTemp;    // °C  [25..89], must be > triggerTemp; also the boiler request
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
    uint8_t heatOffset;         // °C  [0..30] emulated sensor offset below the top probe
    int8_t  tempCalibrationC;   // °C  [-10..10] added to the emulated sensor value to
                                //              compensate the MCP41010 wiper / part tolerance
                                //              (the boiler reading a couple of °C low)
};

struct SensorCalibParams {
    int16_t topOffsetTenths;    // 0.1 °C [-200..200] added to the top NTC reading
    int16_t bottomOffsetTenths; // 0.1 °C [-200..200] added to the bottom NTC reading
};

struct SystemParams {
    uint8_t logLevel;           // ArduinoLog level [0..6]: 0 = silent, 6 = verbose
};

struct DebugParams {
    uint8_t potStep;    // raw MCP41010 wiper step [0..255]
    uint8_t relay;      // heat-pump relay override: 0 = off, 1 = on
};

// Bit positions used by the registry addressing scheme.  The space is split into
// two 16-bit halves:
//
//   bits 0..15   rules.  A rule ID is (1 << bit) and MUST match the rule's getId().
//                bit 0  MinTemperatureRule        bit 4  LowTemperatureBoostRule
//                bit 1  HighProductionYieldRule   bit 5  HeatPumpControlRule (no config)
//                bit 2  HotWaterBoostRule         bit 6  BoilerControlRule
//                bit 3  LegionellaRule            bit 7+ spare rule slots
//
//   bits 16..31  pseudo-rules / system config (no IRule behind them):
//                bit 16 System: Display thresholds (offsets 0..3) and the sensor
//                       calibration offsets (offsets 4..5)
//
// Config registers live at  address = 200 + bitpos*8 + offset  (uniform, no exceptions).
namespace ParameterBit {
    constexpr uint16_t MIN_TEMP        = 0;
    constexpr uint16_t HIGH_PROD       = 1;
    constexpr uint16_t HOT_WATER_BOOST = 2;
    constexpr uint16_t LOW_TEMP_BOOST  = 4;
    constexpr uint16_t BOILER_CONTROL  = 6;
    constexpr uint16_t DEBUG           = 7;    // DebugRule manual pot-step / relay override
    constexpr uint16_t SYSTEM          = 16;   // pseudo rule: display + sensor calibration

    // 32-bit: the system block starts at bit 16.
    constexpr uint32_t SYSTEM_RULE_ID = (1u << SYSTEM);   // 0x00010000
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
        // `ruleId` is only used for logging (rule IDs may exceed 16 bits once the
        // system/pseudo-rule block at bit 16 is used).
        template<typename T> T getConfig(uint32_t ruleId) const;

        // Modbus register I/O.
        bool     writeRegister(uint16_t address, uint16_t value);   // false → NACK
        uint16_t readRegister(uint16_t address) const;

        // Override tracking / status.
        // 32-bit: low half = rule groups (bits 0..15), high half = system groups (bits 16..31).
        uint32_t getOverrideMask() const;
        uint16_t getLastWriteStatus() const;      // 0x0000 = last write OK, 0xFFFF = rejected
        void     clearOverrides(uint32_t ruleMask);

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

        static constexpr size_t   DESCRIPTOR_COUNT = 24;
        static const ParameterDescriptor DESCRIPTORS[DESCRIPTOR_COUNT];
        static constexpr const char* NVS_NAMESPACE = "boiler_cfg";
        // Bumped whenever the register layout changes — or a value range narrows — so
        // stale NVS overrides (keyed by register address) are discarded instead of
        // misapplied.
        static constexpr uint16_t NVS_LAYOUT_VERSION = 5;
        static constexpr const char* NVS_VERSION_KEY = "cfgver";

        int  findDescriptor(uint16_t address) const;
        bool validatePairs(int paramIndex, int32_t prospectiveValue) const;
        void recomputeOverrideMask();
        void logEffectiveConfig() const;   // one-shot config dump; caller must hold _lock
        void persist(size_t index);
        void erasePersisted(size_t index);
        void setStatus(bool accepted);

        mutable SemaphoreHandle_t _lock;
        Preferences _prefs;
        int32_t     _values[DESCRIPTOR_COUNT];
        bool        _overridden[DESCRIPTOR_COUNT];
        uint32_t    _overrideMask;
        uint16_t    _lastWriteStatus;
        bool        _nvsReady;
};

// Explicit specialisations (definitions live in ParameterRegistry.cpp).
template<> MinTempParams       ParameterRegistry::getConfig<MinTempParams>(uint32_t ruleId) const;
template<> HighProdParams      ParameterRegistry::getConfig<HighProdParams>(uint32_t ruleId) const;
template<> LowTempBoostParams  ParameterRegistry::getConfig<LowTempBoostParams>(uint32_t ruleId) const;
template<> DisplayParams       ParameterRegistry::getConfig<DisplayParams>(uint32_t ruleId) const;
template<> BoilerControlParams ParameterRegistry::getConfig<BoilerControlParams>(uint32_t ruleId) const;
template<> SensorCalibParams    ParameterRegistry::getConfig<SensorCalibParams>(uint32_t ruleId) const;
template<> HotWaterBoostParams  ParameterRegistry::getConfig<HotWaterBoostParams>(uint32_t ruleId) const;
template<> SystemParams         ParameterRegistry::getConfig<SystemParams>(uint32_t ruleId) const;
template<> DebugParams          ParameterRegistry::getConfig<DebugParams>(uint32_t ruleId) const;
