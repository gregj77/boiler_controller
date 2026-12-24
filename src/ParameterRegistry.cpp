#include "ParameterRegistry.h"
#include <ArduinoLog.h>
#include <cstdio>

// Out-of-class definition required in C++11 when the member is ODR-used.
constexpr size_t ParameterRegistry::DESCRIPTOR_COUNT;

// ───────────────────────────────────────────────────────────────────────────
//  Parameter table.  address = 200 + (bitpos * 8) + offset
//  Ranges: [minValue..maxValue].  Defaults are the compiled fallbacks.
//
//  NOTE: the row ORDER is load-bearing — validatePairs() looks rows up by the
//  MinTemp / LowTempBoost / Display *indices* (0,1 / 8,9 / 10..13).
// ───────────────────────────────────────────────────────────────────────────
const ParameterRegistry::ParameterDescriptor ParameterRegistry::DESCRIPTORS[DESCRIPTOR_COUNT] = {
    // MinTemp (bitpos 0, base 200)
    {200, ParameterBit::MIN_TEMP,       0,   35,     10,    99, false, "MinTemp trigger"},
    {201, ParameterBit::MIN_TEMP,       1,   45,     25,    99, false, "MinTemp target"},
    // HighProd (bitpos 1, base 208)
    {208, ParameterBit::HIGH_PROD,      0,   58,     35,    99, false, "HighProd max temp"},
    {209, ParameterBit::HIGH_PROD,      1,   30,     30,   255, false, "HighProd min run time"},
    {210, ParameterBit::HIGH_PROD,      2,    5,      5,   255, false, "HighProd confirmation time"},
    {211, ParameterBit::HIGH_PROD,      3,   10,      3,   255, false, "HighProd watchdog timeout"},
    {212, ParameterBit::HIGH_PROD,      4, -700, -10000, 10000, true,  "HighProd PV threshold"},
    {213, ParameterBit::HIGH_PROD,      5, 1000, -10000, 10000, true,  "HighProd import limit"},
    // LowTempBoost (bitpos 4, base 232)
    {232, ParameterBit::LOW_TEMP_BOOST, 0,   30,     20,    88, false, "LowTempBoost trigger"},
    {233, ParameterBit::LOW_TEMP_BOOST, 1,   36,     25,    89, false, "LowTempBoost target"},
    // System / Display (bitpos 16, base 328) — system block
    {328, ParameterBit::SYSTEM,         0,   35,     35,    99, false, "Display top cold->med"},
    {329, ParameterBit::SYSTEM,         1,   55,     55,    99, false, "Display top med->high"},
    {330, ParameterBit::SYSTEM,         2,   25,     25,    99, false, "Display bottom cold->med"},
    {331, ParameterBit::SYSTEM,         3,   35,     35,    99, false, "Display bottom med->high"},
    // BoilerControl (bitpos 6, base 248)
    {248, ParameterBit::BOILER_CONTROL, 0,   15,     15,   255, false, "Boiler sensor timeout"},
    {249, ParameterBit::BOILER_CONTROL, 1,   30,     30,   255, false, "Boiler efficiency timeout"},
    {250, ParameterBit::BOILER_CONTROL, 2,   10,      0,    30, false, "Boiler heat offset"},
    // System / sensor calibration (bitpos 16, base 328, offsets 4..5).
    // Signed tenths of a degree: +200 = +20.0 °C, -200 = -20.0 °C.
    // NOTE: appended at the END on purpose — the row order above is load-bearing.
    {332, ParameterBit::SYSTEM,         4,    0,   -200,   200, true,  "Sensor top offset (0.1C)"},
    {333, ParameterBit::SYSTEM,         5,    0,   -200,   200, true,  "Sensor bottom offset (0.1C)"},
    // HotWaterBoost (bitpos 2, base 216).  Appended here as well, so the index of every
    // row above stays unchanged.
    {216, ParameterBit::HOT_WATER_BOOST, 0,  65,     25,    89, false, "HotWaterBoost target"},
    // System / diagnostics (bitpos 16, base 328, offset 6).  Appended last, like the two
    // rows above, so the index of every earlier row stays put.
    {334, ParameterBit::SYSTEM,         6,    5,      0,     6, false, "System log level"},
    // BoilerControl (bitpos 6, base 248, offset 3).  Appended last (like the rows above), so
    // the index of every earlier row stays put — validatePairs() indexes rows by position.
    {251, ParameterBit::BOILER_CONTROL, 3,    0,    -10,    10, true,  "Boiler sensor calib"},
    // Debug (bitpos 7, base 256).  Manual hardware override used only while DebugRule
    // owns the hardware (host command CMD_DEBUG_OVERRIDE, ID 5): a raw MCP41010 pot
    // step and a direct heat-pump relay state.  Appended last, like the rows above, so
    // the index of every earlier row stays put.  The default pot step (232) is the
    // idle / off position the boiler already sits at, so a fresh board powers up safe.
    {256, ParameterBit::DEBUG,          0,  232,      0,   255, false, "Debug pot step"},
    {257, ParameterBit::DEBUG,          1,    0,      0,     1, false, "Debug relay state"},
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

        // A register-layout change invalidates every persisted override (they are
        // keyed by register address), so drop the whole namespace once.
        const uint16_t storedVersion = _prefs.getUShort(NVS_VERSION_KEY, 0);
        if (storedVersion != NVS_LAYOUT_VERSION) {
            Log.warningln("[CONFIG] Register layout changed (v%u -> v%u), discarding persisted overrides",
                          storedVersion, NVS_LAYOUT_VERSION);
            _prefs.clear();
            _prefs.putUShort(NVS_VERSION_KEY, NVS_LAYOUT_VERSION);
        }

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
            char maskText[11];
            snprintf(maskText, sizeof(maskText), "0x%08lX", static_cast<unsigned long>(_overrideMask));
            Log.infoln("[CONFIG] Loaded %d overridden parameter(s) from NVS, override mask %s",
                         overriddenCount, maskText);
        } else {
            Log.infoln("[CONFIG] No NVS overrides found, using compiled defaults");
        }
    } else {
        Log.errorln("[CONFIG] Failed to open NVS namespace '%s', using compiled defaults", NVS_NAMESPACE);
    }

    logEffectiveConfig();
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
    // Deliberately silent.  ModbusDriver::syncConfigRegisters() calls this once per
    // descriptor — twice per Modbus transaction — from the task that has to answer the
    // master, so logging here floods UART0 and delays the reply.  The effective
    // configuration is dumped once at boot instead (logEffectiveConfig()).
    RegistryLock guard(_lock);
    const int paramIndex = findDescriptor(address);
    return (paramIndex >= 0) ? static_cast<uint16_t>(_values[paramIndex]) : 0;
}

// One-shot dump of the effective configuration.  This used to be emitted from
// readRegister(), which turned it into a per-Modbus-transaction firehose.
// Called with the registry lock held (like recomputeOverrideMask()).
void ParameterRegistry::logEffectiveConfig() const {
    for (size_t paramIndex = 0; paramIndex < DESCRIPTOR_COUNT; ++paramIndex) {
        Log.traceln("[CONFIG] Effective reg %u (%s): %d", DESCRIPTORS[paramIndex].address,
                    DESCRIPTORS[paramIndex].name, static_cast<int>(_values[paramIndex]));
    }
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

uint32_t ParameterRegistry::getOverrideMask() const {
    RegistryLock guard(_lock);
    return _overrideMask;
}

uint16_t ParameterRegistry::getLastWriteStatus() const {
    RegistryLock guard(_lock);
    return _lastWriteStatus;
}

void ParameterRegistry::clearOverrides(uint32_t ruleMask) {
    RegistryLock guard(_lock);

    uint32_t clearedBits = 0;
    for (size_t paramIndex = 0; paramIndex < DESCRIPTOR_COUNT; ++paramIndex) {
        const uint32_t bit = (1u << DESCRIPTORS[paramIndex].bitpos);
        if ((ruleMask & bit) != 0 && _overridden[paramIndex]) {
            _values[paramIndex] = DESCRIPTORS[paramIndex].defaultValue;
            _overridden[paramIndex] = false;
            erasePersisted(paramIndex);
            clearedBits |= bit;
        }
    }
    recomputeOverrideMask();

    char maskText[11];
    snprintf(maskText, sizeof(maskText), "0x%08lX", static_cast<unsigned long>(ruleMask));

    if (clearedBits != 0) {
        Log.noticeln("[CONFIG] Cleared overrides for mask %s -> restored defaults", maskText);
    } else {
        Log.verboseln("[CONFIG] Clear overrides mask %s: no overrides present", maskText);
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
    uint32_t mask = 0;
    for (size_t paramIndex = 0; paramIndex < DESCRIPTOR_COUNT; ++paramIndex) {
        if (_overridden[paramIndex]) {
            mask |= (1u << DESCRIPTORS[paramIndex].bitpos);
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
//
//  None of these logs per call: they are called from the rules' own processing
//  paths (timers, sensor notifications) up to several times per second, which
//  would flood the console at the default TRACE level.  The effective values are
//  dumped once at boot by logEffectiveConfig() instead.
// ───────────────────────────────────────────────────────────────────────────

template<>
MinTempParams ParameterRegistry::getConfig<MinTempParams>(uint32_t ruleId) const {
    MinTempParams cfg;
    {
        RegistryLock guard(_lock);
        cfg.triggerTemp = static_cast<uint8_t>(_values[0]);
        cfg.targetTemp  = static_cast<uint8_t>(_values[1]);
    }
    (void)ruleId;
    return cfg;
}

template<>
HighProdParams ParameterRegistry::getConfig<HighProdParams>(uint32_t ruleId) const {
    HighProdParams cfg;
    {
        RegistryLock guard(_lock);
        cfg.maxTemp      = static_cast<uint8_t>(_values[2]);
        cfg.minRunTime   = static_cast<uint8_t>(_values[3]);
        cfg.confirmTime  = static_cast<uint8_t>(_values[4]);
        cfg.watchdogTime = static_cast<uint8_t>(_values[5]);
        cfg.pvThreshold  = static_cast<int16_t>(_values[6]);
        cfg.importLimit  = static_cast<int16_t>(_values[7]);
    }
    (void)ruleId;
    return cfg;
}

template<>
LowTempBoostParams ParameterRegistry::getConfig<LowTempBoostParams>(uint32_t ruleId) const {
    LowTempBoostParams cfg;
    {
        RegistryLock guard(_lock);
        cfg.triggerTemp = static_cast<uint8_t>(_values[8]);
        cfg.targetTemp  = static_cast<uint8_t>(_values[9]);
    }
    (void)ruleId;
    return cfg;
}

template<>
DisplayParams ParameterRegistry::getConfig<DisplayParams>(uint32_t ruleId) const {
    DisplayParams cfg;
    {
        RegistryLock guard(_lock);
        cfg.topLowMed  = static_cast<uint8_t>(_values[10]);
        cfg.topMedHigh = static_cast<uint8_t>(_values[11]);
        cfg.botLowMed  = static_cast<uint8_t>(_values[12]);
        cfg.botMedHigh = static_cast<uint8_t>(_values[13]);
    }
    (void)ruleId;
    return cfg;
}

template<>
BoilerControlParams ParameterRegistry::getConfig<BoilerControlParams>(uint32_t ruleId) const {
    BoilerControlParams cfg;
    {
        RegistryLock guard(_lock);
        cfg.sensorTimeout     = static_cast<uint8_t>(_values[14]);
        cfg.efficiencyTimeout = static_cast<uint8_t>(_values[15]);
        cfg.heatOffset        = static_cast<uint8_t>(_values[16]);
        cfg.tempCalibrationC  = static_cast<int8_t>(_values[21]);
    }
    (void)ruleId;
    return cfg;
}

template<>
SensorCalibParams ParameterRegistry::getConfig<SensorCalibParams>(uint32_t ruleId) const {
    SensorCalibParams cfg;
    {
        RegistryLock guard(_lock);
        cfg.topOffsetTenths    = static_cast<int16_t>(_values[17]);
        cfg.bottomOffsetTenths = static_cast<int16_t>(_values[18]);
    }
    // No trace log: this accessor is polled by TemperatureSensor::checkReading() once per
    // sample and per probe, so a per-call log would flood the console.
    (void)ruleId;
    return cfg;
}

template<>
HotWaterBoostParams ParameterRegistry::getConfig<HotWaterBoostParams>(uint32_t ruleId) const {
    HotWaterBoostParams cfg;
    {
        RegistryLock guard(_lock);
        cfg.targetTemp = static_cast<uint8_t>(_values[19]);
    }
    (void)ruleId;
    return cfg;
}

template<>
SystemParams ParameterRegistry::getConfig<SystemParams>(uint32_t ruleId) const {
    // No trace log here on purpose: this accessor is polled once a second by
    // Application::applyConfiguredLogLevel() and would otherwise spam the console.
    (void)ruleId;
    SystemParams cfg;
    {
        RegistryLock guard(_lock);
        cfg.logLevel = static_cast<uint8_t>(_values[20]);
    }
    return cfg;
}

template<>
DebugParams ParameterRegistry::getConfig<DebugParams>(uint32_t ruleId) const {
    (void)ruleId;
    DebugParams cfg;
    {
        RegistryLock guard(_lock);
        cfg.potStep = static_cast<uint8_t>(_values[22]);
        cfg.relay   = static_cast<uint8_t>(_values[23]);
    }
    return cfg;
}
