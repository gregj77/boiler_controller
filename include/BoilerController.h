#pragma once
#include <Arduino.h>
#include <functional>

class BoilerController final {
    public:
        using BoilerStatusCallback = std::function<void(float outputTemp, bool relayOn)>;
    private:
        static constexpr uint8_t MOSI_PIN = 40;
        static constexpr uint8_t SCK_PIN = 41;
        static constexpr uint8_t CS_PIN = 42;
        static constexpr uint8_t RELAY_PIN = 38;

        struct NtcPoint {
            float temp;
            float ohms;
        };

        static constexpr float MCP_MAX_OHMS = 10000.0f;
        static constexpr int NTC_TABLE_SIZE = 14;
        // Emulated NTC resistance vs temperature, taken from the boiler's own sensor
        // table (manual §17.6).  Row 0 is the hardware floor: the MCP41010 at step 0
        // is MCP_MAX_OHMS (~10 kOhm), i.e. ~25.2 °C.  Points every 5 °C keep the
        // linear interpolation error well below one pot step.
        static constexpr NtcPoint NTC_TABLE[NTC_TABLE_SIZE] = {
            {25.2f, 10000.0f}, {30.0f, 8138.0f}, {35.0f, 6589.0f}, {40.0f, 5367.0f},
            {45.0f, 4398.0f},  {50.0f, 3624.0f}, {55.0f, 3002.0f}, {60.0f, 2500.0f},
            {65.0f, 2092.0f},  {70.0f, 1759.0f}, {75.0f, 1486.0f}, {80.0f, 1260.0f},
            {85.0f, 1074.0f},  {90.0f, 918.0f}
        };

        // 90 °C / step 232 is the "off" sentinel (≈918 Ω); a defined power-on value keeps
        // the boiler from ever seeing an uninitialised wiper position before the first write.
        float _currentTemp = 90.0f;
        uint8_t _digitalOutputValue = 232;        
        bool _relayEnabled = false;
        BoilerStatusCallback _onStatusChanged;

    public:
        explicit BoilerController(BoilerStatusCallback callback = nullptr) noexcept;

        void setOutputTemperature(float temperature);

        // Raw MCP41010 wiper step (0..255), bypassing the °C -> resistance -> step
        // mapping.  Used by DebugRule for manual hardware bring-up; the temperature
        // mapping is not applied, so `_currentTemp` is left untouched.
        void setOutputStep(uint8_t step);

        void toggleHeatPump(bool enable);

        float getOutputTemperature() const { return _currentTemp; }
        uint8_t getOutputStep() const { return _digitalOutputValue; }
        bool isHeatPumpEnabled() const { return _relayEnabled; }

        BoilerController(const BoilerController&) = delete;
        BoilerController(BoilerController&&) = delete;
        BoilerController& operator=(const BoilerController&) = delete;
        BoilerController& operator=(BoilerController&&) = delete;

    private:
        void mapTemperature(float targetTemp, float& adjustedTemperature, uint8_t& digitalOutputValue) const;
};