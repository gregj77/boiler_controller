#include "TemperatureDisplay.h"
#include "ParameterRegistry.h"
#include <memory>
#include <ArduinoLog.h>

#define TOP_COLD_PIN 37
#define TOP_MED_PIN 36
#define TOP_HIGH_PIN 35

#define BOTTOM_COLD_PIN 12
#define BOTTOM_MED_PIN 13
#define BOTTOM_HIGH_PIN 14

TemperatureDisplay::TemperatureDisplay(const char* name, bool isTopTank, uint8_t coldTempLedPin, uint8_t midTempLedPin, uint8_t highTempLedPin, const ParameterRegistry& registry) noexcept
: _coldTempLedPin(coldTempLedPin)
, _midTempLedPin(midTempLedPin)
, _highTempLedPin(highTempLedPin)
, _registry(registry)
, _isTopTank(isTopTank)
, _name(name) {

  pinMode(coldTempLedPin, OUTPUT); // blue
  pinMode(midTempLedPin, OUTPUT); // yellow
  pinMode(highTempLedPin, OUTPUT); // red
};

TemperatureDisplay TemperatureDisplay::createTopTemperatureDisplay(ParameterRegistry& registry) noexcept {
    return TemperatureDisplay("top", true, TOP_COLD_PIN, TOP_MED_PIN, TOP_HIGH_PIN, registry);
}

TemperatureDisplay TemperatureDisplay::createBottomTemperatureDisplay(ParameterRegistry& registry) noexcept {
    return TemperatureDisplay("bottom", false, BOTTOM_COLD_PIN, BOTTOM_MED_PIN, BOTTOM_HIGH_PIN, registry);
}

TempReading TemperatureDisplay::onNewTemperatureReading(float temperature) {
    const DisplayParams cfg = _registry.getConfig<DisplayParams>(ParameterBit::SYSTEM_RULE_ID);
    const float lowToMedTempLimit = _isTopTank ? cfg.topLowMed : cfg.botLowMed;
    const float medToHighTempLimit = _isTopTank ? cfg.topMedHigh : cfg.botMedHigh;

    bool isCold = temperature <= lowToMedTempLimit;
    bool isMid = temperature > lowToMedTempLimit && temperature <= medToHighTempLimit;
    bool isHigh = temperature > medToHighTempLimit;
    digitalWrite(_coldTempLedPin, isCold);
    digitalWrite(_midTempLedPin, isMid);
    digitalWrite(_highTempLedPin, isHigh);


    TempReading result = isHigh 
    ? TempReading::High 
    : isCold 
        ? TempReading::Low 
        : TempReading::Medium;

    DisplayData data(temperature, result);
    Log.verbose("[DISPLAY] %s: %p\n", _name, data);

    return result;
}

TemperatureDisplay::DisplayData:: DisplayData(float temp, TempReading reading): temperature(temp), status(reading) {
}

size_t TemperatureDisplay::DisplayData::printTo(Print &p) const {
    size_t bytesSent = 0;
    bytesSent += p.print("temp: ");
    bytesSent += p.print(temperature);
    bytesSent += p.print("°C, status: ");
    const char* statusStr = status == TempReading::High ? "HIGH" : status == TempReading::Medium ? "MEDIUM" : "LOW";
    bytesSent += p.print(statusStr);
    return bytesSent;
}

void TemperatureDisplay::onMeasureError() {
    digitalWrite(_coldTempLedPin, HIGH);
    digitalWrite(_midTempLedPin, HIGH);
    digitalWrite(_highTempLedPin, HIGH);
}