#include <Arduino.h>
#include "esp_heap_caps.h"
#include <ArduinoLog.h>
#include "Application.h"


Application app;

void setup() {
  pinMode(LED_BUILTIN, OUTPUT);
  digitalWrite(LED_BUILTIN, LOW);
  Serial.begin(115200);
  // The console verbosity is a runtime setting (config register 334, default TRACE = 5).
  // The level passed here is only the fallback for the first milliseconds of boot, until
  // Application::setup() applies the configured one.
  Log.begin(LOG_LEVEL_VERBOSE, &Serial);

  app.setup();
  Log.info("Setup complete!");
}

void loop() {
  app.processLoop();
}
