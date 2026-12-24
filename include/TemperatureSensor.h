#pragma once
#include <vector>
#include <functional>
#include <Arduino.h>

class ParameterRegistry;

class TemperatureSensor final {
    public:
        using TemperatureReadingCallback = std::function<void(float)>;

        class Sensors final {
            private:
                std::vector<TemperatureSensor> _sensors;
                bool _isInitialized;

            public:
                explicit Sensors(std::initializer_list<TemperatureSensor> sensors) noexcept;
                Sensors(TemperatureSensor&& other) = delete;
                Sensors(const Sensors&) = delete;
                Sensors& operator=(Sensors&&) = delete;
                Sensors& operator=(const Sensors&) = delete;

                void setup();
                void requireSensorUpdate();

            private:
                void onTaskLoopStarted();
        };

    private:
        static constexpr float B_COEFF = 3950; // beta coefficient
        static constexpr float R_NOMINAL = 10000; // nominal termistor resistance
        static constexpr float T_NOMINAL = 25; // nominal working temperature 
        static constexpr float R_SERIES = 10000; // serial resisotor's value
        static constexpr float MAX_REF_VOLTAGE = 3300; 
        static constexpr float T_KELVIN = 273.15;
        // Exponential-filter coefficient.  The probes sit on a slow thermal mass (a DHW
        // tank), so a small alpha (long time constant) is right: it averages out the ADC
        // noise that otherwise leaks straight into the boiler's emulated NTC and makes its
        // displayed reading drift by a degree or two.  0.05 ≈ 20 s time constant.
        static constexpr float ALPHA = 0.05f;
        static constexpr int READ_INTERVAL_MILLIS = 1000;
        static constexpr float CHANGE_DELTA = 0.5f;
        // ADC oversampling: average this many fast reads per sample to knock the sensor
        // noise down by roughly sqrt(N) before the exponential filter and the
        // range/plausibility checks run.
        static constexpr int OVERSAMPLE_COUNT = 8;
        // Consecutive invalid samples required before a probe is declared faulty.  One bad sample is
        // ADC noise; reporting it immediately would latch the boiler / heat-pump rules as `Tripped`
        // (and that latch survives reboots), so five consecutive failures are required.  While the
        // fault persists an error is reported once per five samples (the Modbus status keeps showing
        // `Error` in between, because an ignored sample never rewrites it).
        static constexpr uint8_t INVALID_SAMPLES_BEFORE_ERROR = 5;

        const uint8_t _srcPin;
        const char* _name;
        const ParameterRegistry& _registry;
        const bool _isTopTank;
        float _currentTemperature = 0;
        float _lastReportedTemperature = 0;
        float _resistance = 0;
        bool _firstReading = true;
        uint8_t _invalidCount = 0;
        TemperatureReadingCallback _onTempChanged;

        explicit TemperatureSensor(uint8_t srcPin, const char* name, bool isTopTank, const ParameterRegistry& registry, TemperatureReadingCallback cb) noexcept;

    public:

        static TemperatureSensor createTopTankSensor(const ParameterRegistry& registry, TemperatureReadingCallback sensorCallback) noexcept;
        static TemperatureSensor createBottomTankSensor(const ParameterRegistry& registry, TemperatureReadingCallback sensorCallback) noexcept;

        TemperatureSensor(TemperatureSensor&& other) noexcept;
        TemperatureSensor() = delete;
        TemperatureSensor(const TemperatureSensor&) = delete;
        TemperatureSensor& operator=(TemperatureSensor&&) = delete;
        TemperatureSensor& operator=(const TemperatureSensor&) = delete;

        inline float getTemp() const { return _currentTemperature; }
        inline float getResistance() const { return _resistance; }
        inline const char* getName() const { return _name; }

    private:
        void checkReading(bool notifyOutput);
};