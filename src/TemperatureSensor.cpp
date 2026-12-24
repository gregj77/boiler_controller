#include <Arduino.h>
#include <ArduinoLog.h>
#include "TemperatureSensor.h"
#include "ParameterRegistry.h"

#define NTC_TANK_BOTTOM_PIN 4
#define NTC_TANK_UP_PIN 5


TemperatureSensor TemperatureSensor::createTopTankSensor(const ParameterRegistry& registry, TemperatureReadingCallback sensorCallback) noexcept {
    return TemperatureSensor(NTC_TANK_UP_PIN, "top", true, registry, std::move(sensorCallback));
}

TemperatureSensor TemperatureSensor::createBottomTankSensor(const ParameterRegistry& registry, TemperatureReadingCallback sensorCallback) noexcept {
    return TemperatureSensor(NTC_TANK_BOTTOM_PIN, "bottom", false, registry, std::move(sensorCallback));
}

TemperatureSensor::Sensors::Sensors(std::initializer_list<TemperatureSensor> sensors) noexcept {
    _sensors.reserve(sensors.size());
    for (auto& sensor : sensors) {
        _sensors.emplace_back(std::move(const_cast<TemperatureSensor&>(sensor)));
    }
}

TemperatureSensor::TemperatureSensor(uint8_t srcPin, const char* name, bool isTopTank, const ParameterRegistry& registry, TemperatureReadingCallback callback) noexcept
: _srcPin(srcPin)
, _name(name)
, _registry(registry)
, _isTopTank(isTopTank)
, _onTempChanged(std::move(callback)) {
}

TemperatureSensor::TemperatureSensor(TemperatureSensor&& other) noexcept 
: _srcPin(other._srcPin)
, _name(std::move(other._name))
, _registry(other._registry)
, _isTopTank(other._isTopTank)
, _onTempChanged(std::move(other._onTempChanged)) { 

    this->_currentTemperature = other._currentTemperature;
    this->_lastReportedTemperature = other._lastReportedTemperature;
    this->_resistance = other._resistance;
    this->_firstReading = other._firstReading;
}

void TemperatureSensor::Sensors::setup() {
    if (_isInitialized) {
        return;
    }

    _isInitialized = true;

    analogReadResolution(12);

    xTaskCreatePinnedToCore([](void* ptr) {
        static_cast<TemperatureSensor::Sensors*>(ptr)->onTaskLoopStarted();
    }, "TempReading", 5120, this, 1, NULL, 1);
}

void TemperatureSensor::Sensors::onTaskLoopStarted() {

    TickType_t delay =  pdMS_TO_TICKS(READ_INTERVAL_MILLIS);
    vTaskDelay(delay * 5);
    Log.noticeln("[TEMP] Task loop started with %d sensors", _sensors.size());
    int i = 0; 

    while (true) {

        for (auto& sensor : _sensors) {
            sensor.checkReading(i == 0);
        }
        if (i >= 10) { i = 0; } else { ++i; };
  
        vTaskDelay(delay);
    }
}

void TemperatureSensor::Sensors::requireSensorUpdate() {
    for (auto& sensor : _sensors) {
        sensor._firstReading = true;
    }
}


void TemperatureSensor::checkReading(bool notifyOutput) {
    // Oversample the ADC: several fast reads averaged together cut the sensor noise by
    // roughly sqrt(N).  Clearly out-of-range samples are dropped instead of averaged in,
    // so a single glitch cannot pull the mean toward the rails; if *every* sample is out
    // of range the mean stays 0 and the debounced error path below takes over.
    float mv = 0.0f;
    int validSamples = 0;
    for (int i = 0; i < OVERSAMPLE_COUNT; ++i) {
        const float sample = analogReadMilliVolts(_srcPin);
        if (sample > 0.0f && sample < MAX_REF_VOLTAGE) {
            mv += sample;
            ++validSamples;
        }
    }
    mv = (validSamples > 0) ? (mv / static_cast<float>(validSamples)) : 0.0f;

    if (mv <= 0 || mv >= MAX_REF_VOLTAGE) {
        // Debounce: one bad sample is ADC noise, not a dead probe.  Only after
        // INVALID_SAMPLES_BEFORE_ERROR consecutive failures is the error reported, so a single glitch
        // can no longer latch the boiler / heat-pump rules as `Tripped` (a latch that survives reboots
        // and, without a Modbus master, leaves the heating off for good).
        if (_invalidCount < INVALID_SAMPLES_BEFORE_ERROR) {
            ++_invalidCount;
            if (_invalidCount < INVALID_SAMPLES_BEFORE_ERROR) {
                Log.traceln("[TEMP] sensor=%s invalid sample %d/%d (ignored): %F mV",
                              _name, _invalidCount, INVALID_SAMPLES_BEFORE_ERROR, mv);
                return;
            }
        }
        Log.warningln("[TEMP] sensor=%s invalid reading (%F mV) for %d samples, reporting error",
                      _name, mv, INVALID_SAMPLES_BEFORE_ERROR);
        _invalidCount = 0;      // start a new window: the status stays "Error" until a valid sample
        if (_onTempChanged) {
            _onTempChanged(NAN);
        }
        return;        
    }

    _resistance = R_SERIES * (mv / (MAX_REF_VOLTAGE - mv));

    float steinhart = _resistance / R_NOMINAL;
    steinhart = log(steinhart);
    steinhart /= B_COEFF;
    steinhart += 1.0 / (T_NOMINAL + T_KELVIN);
    steinhart = 1.0 / steinhart;
    
    float currentReading = (steinhart - 273.15);

    // Sensor-calibration offset from the system config block (signed tenths of a
    // degree).  Applied *before* the plausibility check on purpose: a calibrated
    // value that leaves the supported range is then reported as an error instead
    // of leaking into the Modbus registers as a wrapped uint16_t.
    const SensorCalibParams calib = _registry.getConfig<SensorCalibParams>(ParameterBit::SYSTEM_RULE_ID);
    const int16_t offsetTenths = _isTopTank ? calib.topOffsetTenths : calib.bottomOffsetTenths;
    if (offsetTenths != 0) {
        currentReading += static_cast<float>(offsetTenths) / 10.0f;
    }

    if (currentReading <= 0.0f || currentReading >= 95.0f) {
        if (_invalidCount < INVALID_SAMPLES_BEFORE_ERROR) {
            ++_invalidCount;
            if (_invalidCount < INVALID_SAMPLES_BEFORE_ERROR) {
                Log.traceln("[TEMP] sensor=%s reading %F °C out of range, sample %d/%d (ignored)",
                              _name, currentReading, _invalidCount, INVALID_SAMPLES_BEFORE_ERROR);
                return;
            }
        }
        Log.errorln("[TEMP] SENSOR RANGE EXCEEDED: %s reading %F °C for %d samples",
                    _name, currentReading, INVALID_SAMPLES_BEFORE_ERROR);
        _invalidCount = 0;      // start a new window: the status stays "Error" until a valid sample
        if (_onTempChanged) {
            _onTempChanged(NAN); 
        }
        _firstReading = true;
        return;
    }

    // A valid temperature means the probe is alive again.
    _invalidCount = 0;

    bool shouldNotify = false;

    if (_firstReading) {
        _currentTemperature = currentReading;
        _lastReportedTemperature = currentReading;
        _firstReading = false;
        shouldNotify = true;
    } else {
        _currentTemperature = _currentTemperature + ALPHA * (currentReading - _currentTemperature);

        if (abs(_currentTemperature - _lastReportedTemperature) >= CHANGE_DELTA) {
            shouldNotify = true;
            _lastReportedTemperature = _currentTemperature;
        }
    }

    if (shouldNotify) {
        Log.noticeln("[TEMP] update reading - sensor=%s current=%F °C resistance=%F Ω", _name, _currentTemperature, _resistance);
    } else if (notifyOutput){
        Log.verboseln("[TEMP] sensor=%s current=%F °C resistance=%F Ω", _name, _currentTemperature, _resistance);
    }

    if (shouldNotify && _onTempChanged) {
        _onTempChanged(_currentTemperature);
    }
}