#pragma once

#include <Arduino.h>
#include <Preferences.h>

// ───────────────────────────────────────────────────────────────────────────
//  OtaManager — over-the-air firmware update over WiFi (ArduinoOTA).
//
//  Runs in its own FreeRTOS task: the main loop blocks up to a second in the rule
//  queue, which is far too slow to service an OTA transfer.  The task waits for the
//  WiFi link, then arms ArduinoOTA once per link (and re-arms after a reconnect).
//
//  mDNS is *not* started here: NetworkManager already publishes `<HOSTNAME>.local`,
//  and ArduinoOTA would call MD5/MDNS.begin() a second time.  The device is therefore
//  reached by IP (or by the `.local` name where the OS resolves mDNS, e.g. Bonjour).
//
//  The password lives in NVS (namespace `ota`).  ArduinoOTA only accepts a password
//  *before* its first begin(), so a change made from the console takes effect on the
//  next reboot; the console command says so.
// ───────────────────────────────────────────────────────────────────────────

class OtaManager final {
    public:
        static constexpr const char* HOSTNAME = "watertank";   // matches NetworkManager
        static constexpr size_t PASS_MAX = 32;

        OtaManager() noexcept;
        ~OtaManager();

        OtaManager(const OtaManager&) = delete;
        OtaManager(OtaManager&&) = delete;
        OtaManager& operator=(const OtaManager&) = delete;
        OtaManager& operator=(OtaManager&&) = delete;

        // Load the persisted password and start the serving task.
        void begin();

        bool hasPassword() const { return _password[0] != '\0'; }

        // Store / clear the password (persisted).  Returns false when it is longer
        // than PASS_MAX.  Takes effect on the next reboot.
        bool setPassword(const char* password);
        void clearPassword() { setPassword(""); }

    private:
        static constexpr const char* NVS_NAMESPACE = "ota";
        static constexpr const char* NVS_KEY_PASS = "pass";

        static void taskEntry(void* context);
        void taskLoop();
        void arm();     // (re)configure + ArduinoOTA.begin() for the current link
        void disarm();  // ArduinoOTA.end() — a later reconnect re-arms cleanly

        Preferences _prefs;
        bool _nvsReady;
        char _password[PASS_MAX + 1];
        bool _armed;
        bool _taskStarted;
};
