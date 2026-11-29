#include "ParameterRegistry.h"
#include <ArduinoLog.h>
#include <cstdio>

// Out-of-class definition required in C++11 when the member is ODR-used.
constexpr size_t ParameterRegistry::DESCRIPTOR_COUNT;

// ───────────────────────────────────────────────────────────────────────────
//  Parameter table.  address = 200 + (bitpos * 8) + offset
//  Ranges: [minValue..maxValue].  Defaults are the compiled fallbacks.
// ───────────────────────────────────────────────────────────────────────────
const ParameterRegistry::ParameterDescriptor ParameterRegistry::DESCRIPTORS[DESCRIPTOR_COUNT] = {
    // MinTemp (bitpos 0, base 200)
    {200, ParameterBit::MIN_TEMP,       0,   35,     35,    99, false, "MinTemp trigger"},
    {201, ParameterBit::MIN_TEMP,       1,   45,     45,    99, false, "MinTemp target"},
    // HighProd (bitpos 1, base 208)
    {208, ParameterBit::HIGH_PROD,      0,   58,     58,    99, false, "HighProd max temp"},
    {209, ParameterBit::HIGH_PROD,      1,   30,     30,   255, false, "HighProd min run time"},
    {210, ParameterBit::HIGH_PROD,      2,    5,      5,   255, false, "HighProd confirmation time"},
    {211, ParameterBit::HIGH_PROD,      3,    3,      3,   255, false, "HighProd watchdog timeout"},
    {212, ParameterBit::HIGH_PROD,      4, -700, -10000, 10000, true,  "HighProd PV threshold"},
    {213, ParameterBit::HIGH_PROD,      5, 1000,      0, 10000, false, "HighProd import limit"},
    // LowTempBoost (bitpos 4, base 232)
    {232, ParameterBit::LOW_TEMP_BOOST, 0,   30,     20,    99, false, "LowTempBoost trigger"},
    {233, ParameterBit::LOW_TEMP_BOOST, 1,   36,     20,    99, false, "LowTempBoost target"},
    // System / Display (bitpos 5, base 240)
    {240, ParameterBit::SYSTEM,         0,   35,     35,    99, false, "Display top cold->med"},
    {241, ParameterBit::SYSTEM,         1,   55,     55,    99, false, "Display top med->high"},
    {242, ParameterBit::SYSTEM,         2,   25,     25,    99, false, "Display bottom cold->med"},
    {243, ParameterBit::SYSTEM,         3,   35,     35,    99, false, "Display bottom med->high"},
    // BoilerControl (bitpos 15, base 320)
    {320, ParameterBit::BOILER_CONTROL, 0,   15,     15,   255, false, "Boiler sensor timeout"},
    {321, ParameterBit::BOILER_CONTROL, 1,   30,     30,   255, false, "Boiler efficiency timeout"},
};

namespace {
    // RAII guard: acquires the registry mutex in the constructor and releases it
    // on scope exit, so no early return can leak the lock.
    class RegistryLock final {
        public:
            explicit RegistryLock(SemaphoreHandle_t semaphore) : _semaphore(semaphore) {
                xSemaphoreTake(_semaphore, portMAX_DELAY);
            }
            ~RegistryLock() {
                xSemaphoreGive(_semaphore);
            }
            RegistryLock(const RegistryLock&) = delete;
            RegistryLock& operator=(const RegistryLock&) = delete;
        private:
            SemaphoreHandle_t _semaphore;
    };
}

ParameterRegistry::ParameterRegistry() noexcept
: _lock(xSemaphoreCreateMutex())
, _overrideMask(0)
, _lastWriteStatus(0)
, _nvsReady(false) {
    for (size_t i = 0; i < DESCRIPTOR_COUNT; ++i) {
        _values[i] = DESCRIPTORS[i].defaultValue;
        _overridden[i] = false;
    }
    Log.noticeln("[CONFIG] ParameterRegistry created with %d parameters",
                 static_cast<int>(DESCRIPTOR_COUNT));
}

ParameterRegistry::~ParameterRegistry() {
    if (_nvsReady) {
        _prefs.end();
    }
    if (_lock != nullptr) {
        vSemaphoreDelete(_lock);
        _lock = nullptr;
    }
}

void ParameterRegistry::begin() {
    if (_lock == nullptr) {
        Log.errorln("[CONFIG] Registry mutex missing, cannot initialise");
        return;
    }

    RegistryLock guard(_lock);

    for (size_t paramIndex = 0; paramIndex < DESCRIPTOR_COUNT; ++paramIndex) {
        _values[paramIndex] = DESCRIPTORS[paramIndex].defaultValue;
        _overridden[paramIndex] = false;
    }
    _overrideMask = 0;
    _lastWriteStatus = 0;

    if (_prefs.begin(NVS_NAMESPACE, false)) {
        _nvsReady = true;
        int overriddenCount = 0;
        for (size_t paramIndex = 0; paramIndex < DESCRIPTOR_COUNT; ++paramIndex) {
            char key[16];
            snprintf(key, sizeof(key), "v%u", DESCRIPTORS[paramIndex].address);
            if (_prefs.isKey(key)) {
                const uint16_t rawValue = _prefs.getUShort(key, 0);
                _values[paramIndex] = DESCRIPTORS[paramIndex].isSigned
                                    ? static_cast<int32_t>(static_cast<int16_t>(rawValue))
                                    : static_cast<int32_t>(rawValue);
                _overridden[paramIndex] = true;
                ++overriddenCount;
            }
        }
        recomputeOverrideMask();
        if (overriddenCount > 0) {
            Log.infoln("[CONFIG] Loaded %d overridden parameter(s) from NVS, override mask 0x%04X",
                         overriddenCount, _overrideMask);
        } else {
            Log.infoln("[CONFIG] No NVS overrides found, using compiled defaults");
        }
    } else {
        Log.errorln("[CONFIG] Failed to open NVS namespace '%s', using compiled defaults", NVS_NAMESPACE);
    }
}

bool ParameterRegistry::writeRegister(uint16_t address, uint16_t value) {
    RegistryLock guard(_lock);

    const int paramIndex = findDescriptor(address);
    if (paramIndex < 0) {
        Log.warningln("[CONFIG] Write to reserved register %u ignored", address);
        setStatus(false);
        return false;
    }

    const ParameterDescriptor& descriptor = DESCRIPTORS[paramIndex];
    const int32_t prospectiveValue = descriptor.isSigned
                                   ? static_cast<int32_t>(static_cast<int16_t>(value))
                                   : static_cast<int32_t>(value);

    if (prospectiveValue < descriptor.minValue || prospectiveValue > descriptor.maxValue) {
        Log.warningln("[CONFIG] Write reg %u (%s) rejected: %d out of range [%d..%d]",
                      address, descriptor.name, prospectiveValue,
                      descriptor.minValue, descriptor.maxValue);
        setStatus(false);
        return false;
    }

    if (!validatePairs(paramIndex, prospectiveValue)) {
        setStatus(false);
        return false;
    }

    const int32_t oldValue = _values[paramIndex];
    if (oldValue == prospectiveValue) {
        Log.verboseln("[CONFIG] Write reg %u (%s): already %d, no change",
                      address, descriptor.name, prospectiveValue);
        setStatus(true);
        return true;
    }

    _values[paramIndex] = prospectiveValue;
    _overridden[paramIndex] = true;
    recomputeOverrideMask();
    persist(paramIndex);

    Log.noticeln("[CONFIG] Write reg %u (%s): %d -> %d (override active)",
                 address, descriptor.name, oldValue, prospectiveValue);
    setStatus(true);
    return true;
}

uint16_t ParameterRegistry::readRegister(uint16_t address) const {
    RegistryLock guard(_lock);
    const int paramIndex = findDescriptor(address);
    // Log the signed 32-bit logical value so negative parameters keep their sign.
    const int32_t signedValue = (paramIndex >= 0) ? _values[paramIndex] : 0;
    Log.traceln("[CONFIG] Read reg %u (%s): %d",
                address, (paramIndex >= 0) ? DESCRIPTORS[paramIndex].name : "reserved",
                static_cast<int>(signedValue));
    return static_cast<uint16_t>(signedValue);
}

bool ParameterRegistry::validatePairs(int paramIndex, int32_t prospectiveValue) const {
    static const int PAIR_LOWER[] = {0, 8, 10, 12};
    static const int PAIR_UPPER[] = {1, 9, 11, 13};
    static const size_t PAIR_COUNT = 4;

    for (size_t pairIndex = 0; pairIndex < PAIR_COUNT; ++pairIndex) {
        const int lowerIndex = PAIR_LOWER[pairIndex];
        const int upperIndex = PAIR_UPPER[pairIndex];
        if (paramIndex != lowerIndex && paramIndex != upperIndex) {
            continue;
        }

        const int32_t lowerValue = (paramIndex == lowerIndex) ? prospectiveValue : _values[lowerIndex];
        const int32_t upperValue = (paramIndex == upperIndex) ? prospectiveValue : _values[upperIndex];

        if (lowerValue >= upperValue) {
            Log.warningln("[CONFIG] Write reg %u (%s) rejected: %d must be less than %s (%d)",
                          DESCRIPTORS[paramIndex].address, DESCRIPTORS[paramIndex].name,
                          lowerValue, DESCRIPTORS[upperIndex].name, upperValue);
            return false;
        }
    }
    return true;
}

uint16_t ParameterRegistry::getOverrideMask() const {
    RegistryLock guard(_lock);
    return _overrideMask;
}

uint16_t ParameterRegistry::getLastWriteStatus() const {
    RegistryLock guard(_lock);
    return _lastWriteStatus;
}

void ParameterRegistry::clearOverrides(uint16_t ruleMask) {
    RegistryLock guard(_lock);

    uint16_t clearedBits = 0;
    for (size_t paramIndex = 0; paramIndex < DESCRIPTOR_COUNT; ++paramIndex) {
        const uint16_t bit = static_cast<uint16_t>(1u << DESCRIPTORS[paramIndex].bitpos);
        if ((ruleMask & bit) != 0 && _overridden[paramIndex]) {
            _values[paramIndex] = DESCRIPTORS[paramIndex].defaultValue;
            _overridden[paramIndex] = false;
            erasePersisted(paramIndex);
            clearedBits |= bit;
        }
    }
    recomputeOverrideMask();

    if (clearedBits != 0) {
        Log.noticeln("[CONFIG] Cleared overrides for mask 0x%04X -> restored defaults", ruleMask);
    } else {
        Log.verboseln("[CONFIG] Clear overrides mask 0x%04X: no overrides present", ruleMask);
    }
    setStatus(true);
}

int ParameterRegistry::findDescriptor(uint16_t address) const {
    for (size_t paramIndex = 0; paramIndex < DESCRIPTOR_COUNT; ++paramIndex) {
        if (DESCRIPTORS[paramIndex].address == address) {
            return static_cast<int>(paramIndex);
        }
    }
    return -1;
}

void ParameterRegistry::recomputeOverrideMask() {
    uint16_t mask = 0;
    for (size_t paramIndex = 0; paramIndex < DESCRIPTOR_COUNT; ++paramIndex) {
        if (_overridden[paramIndex]) {
            mask |= static_cast<uint16_t>(1u << DESCRIPTORS[paramIndex].bitpos);
        }
    }
    _overrideMask = mask;
}

void ParameterRegistry::persist(size_t index) {
    if (!_nvsReady) {
        return;
    }
    char key[16];
    snprintf(key, sizeof(key), "v%u", DESCRIPTORS[index].address);
    _prefs.putUShort(key, static_cast<uint16_t>(_values[index]));
}

void ParameterRegistry::erasePersisted(size_t index) {
    if (!_nvsReady) {
        return;
    }
    char key[16];
    snprintf(key, sizeof(key), "v%u", DESCRIPTORS[index].address);
    _prefs.remove(key);
}

void ParameterRegistry::setStatus(bool accepted) {
    _lastWriteStatus = accepted ? 0x0000 : 0xFFFF;
}

// ───────────────────────────────────────────────────────────────────────────
//  Typed accessors.  Each returns an immutable snapshot taken under the lock,
//  so callers never hold a reference into mutable registry state.
// ───────────────────────────────────────────────────────────────────────────

template<>
MinTempParams ParameterRegistry::getConfig<MinTempParams>(uint16_t ruleId) const {
    MinTempParams cfg;
    {
        RegistryLock guard(_lock);
        cfg.triggerTemp = static_cast<uint8_t>(_values[0]);
        cfg.targetTemp  = static_cast<uint8_t>(_values[1]);
    }
    Log.traceln("[CONFIG] getConfig<MinTempParams>(rule=%u): trigger=%u, target=%u",
                ruleId, cfg.triggerTemp, cfg.targetTemp);
    return cfg;
}

template<>
HighProdParams ParameterRegistry::getConfig<HighProdParams>(uint16_t ruleId) const {
    HighProdParams cfg;
    {
        RegistryLock guard(_lock);
        cfg.maxTemp      = static_cast<uint8_t>(_values[2]);
        cfg.minRunTime   = static_cast<uint8_t>(_values[3]);
        cfg.confirmTime  = static_cast<uint8_t>(_values[4]);
        cfg.watchdogTime = static_cast<uint8_t>(_values[5]);
        cfg.pvThreshold  = static_cast<int16_t>(_values[6]);
        cfg.importLimit  = static_cast<uint16_t>(_values[7]);
    }
    Log.traceln("[CONFIG] getConfig<HighProdParams>(rule=%u): maxTemp=%u, minRun=%u, confirm=%u, watchdog=%u, pv=%d, import=%u",
                ruleId, cfg.maxTemp, cfg.minRunTime, cfg.confirmTime, cfg.watchdogTime,
                static_cast<int>(cfg.pvThreshold), cfg.importLimit);
    return cfg;
}

template<>
LowTempBoostParams ParameterRegistry::getConfig<LowTempBoostParams>(uint16_t ruleId) const {
    LowTempBoostParams cfg;
    {
        RegistryLock guard(_lock);
        cfg.triggerTemp = static_cast<uint8_t>(_values[8]);
        cfg.targetTemp  = static_cast<uint8_t>(_values[9]);
    }
    Log.traceln("[CONFIG] getConfig<LowTempBoostParams>(rule=%u): trigger=%u, target=%u",
                ruleId, cfg.triggerTemp, cfg.targetTemp);
    return cfg;
}

template<>
DisplayParams ParameterRegistry::getConfig<DisplayParams>(uint16_t ruleId) const {
    DisplayParams cfg;
    {
        RegistryLock guard(_lock);
        cfg.topLowMed  = static_cast<uint8_t>(_values[10]);
        cfg.topMedHigh = static_cast<uint8_t>(_values[11]);
        cfg.botLowMed  = static_cast<uint8_t>(_values[12]);
        cfg.botMedHigh = static_cast<uint8_t>(_values[13]);
    }
    Log.traceln("[CONFIG] getConfig<DisplayParams>(rule=%u): top=%u/%u, bottom=%u/%u",
                ruleId, cfg.topLowMed, cfg.topMedHigh, cfg.botLowMed, cfg.botMedHigh);
    return cfg;
}

template<>
BoilerControlParams ParameterRegistry::getConfig<BoilerControlParams>(uint16_t ruleId) const {
    BoilerControlParams cfg;
    {
        RegistryLock guard(_lock);
        cfg.sensorTimeout     = static_cast<uint8_t>(_values[14]);
        cfg.efficiencyTimeout = static_cast<uint8_t>(_values[15]);
    }
    Log.traceln("[CONFIG] getConfig<BoilerControlParams>(rule=%u): sensorTimeout=%u, efficiencyTimeout=%u",
                ruleId, cfg.sensorTimeout, cfg.efficiencyTimeout);
    return cfg;
}
