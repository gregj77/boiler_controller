#pragma once

#include <Arduino.h>
#include <memory>

enum TempReading {
    High = 3,
    Medium = 2,
    Low = 1,
    Error = 5
};

class ParameterRegistry;

class TemperatureDisplay final {
    private:
        const uint8_t _coldTempLedPin;
        const uint8_t _midTempLedPin;
        const uint8_t _highTempLedPin;

        const ParameterRegistry& _registry;
        const bool _isTopTank;
        const char* _name;
        explicit TemperatureDisplay(const char* name, bool isTopTank, uint8_t coldTempLedPin, uint8_t midTempLedPin, uint8_t highTempLedPin, const ParameterRegistry& registry) noexcept;

        struct DisplayData : public Printable {
            float temperature; 
            TempReading status;
            DisplayData(float temp, TempReading reading);
            size_t printTo(Print &p) const;
        };

    public:
        static TemperatureDisplay createTopTemperatureDisplay(ParameterRegistry& registry) noexcept;
        static TemperatureDisplay createBottomTemperatureDisplay(ParameterRegistry& registry) noexcept;

        TempReading onNewTemperatureReading(float temperature);

        void onMeasureError();

        TemperatureDisplay() = delete;
        TemperatureDisplay(const TemperatureDisplay&) = delete;
        TemperatureDisplay(TemperatureDisplay&&) = default;
        TemperatureDisplay& operator=(const TemperatureDisplay&) = delete;
        TemperatureDisplay& operator=(TemperatureDisplay&&) = delete;

};