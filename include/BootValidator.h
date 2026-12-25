#pragma once

#include <Arduino.h>

// ───────────────────────────────────────────────────────────────────────────
//  BootValidator — ESP-IDF application rollback for OTA images.
//
//  The prebuilt Arduino bootloader for this platform carries
//  CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE=1, so an image written by an OTA update
//  (ArduinoOTA or the GoWater pull client) is booted in the
//  ESP_OTA_IMG_PENDING_VERIFY state: it must call
//  esp_ota_mark_app_valid_cancel_rollback() once it is satisfied that it works,
//  otherwise the next reboot switches back to the previous image.
//
//  This class closes that loop.  On boot it inspects the running partition; when
//  the image is pending verification it waits HEALTH_WINDOW_MILLIS for the main
//  loop to keep running, then confirms it.  An image that crashes before that
//  window resets the chip, and the bootloader rolls back on its own; an image
//  that hangs without crashing is caught by the CommsWatchdog (or a manual
//  reboot) — after confirmation the safest recovery is the USB / espota path.
//
//  The health gate is deliberately "survived the window without a reset": a
//  transient WiFi / network outage must NOT roll back an otherwise good image.
//  Nothing is done for a normal (already-valid) image — the class is inert.
// ───────────────────────────────────────────────────────────────────────────

class BootValidator final {
    public:
        static constexpr uint32_t HEALTH_WINDOW_MILLIS = 15000;

        BootValidator() noexcept;

        // Inspect the running partition once and log the outcome.
        void begin();

        // Non-blocking; call from the main loop. Confirms the image after the
        // health window.
        void loop();

        bool awaitingVerification() const { return _awaiting; }
        bool confirmed() const { return _confirmed; }
        const char* stateName() const { return _stateName; }

    private:
        bool _checked;
        bool _awaiting;
        bool _confirmed;
        uint32_t _startedAt;
        const char* _stateName;
};
