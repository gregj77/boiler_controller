#pragma once

#include <Arduino.h>
#include <Preferences.h>

#include "FirmwareVersion.h"

class RegisterImage;

// ───────────────────────────────────────────────────────────────────────────
//  OtaClient — pull-style over-the-air update from GoWater.
//
//  The device asks GoWater's agent API whether a newer image is published
//  (GET /agent/v1/update?current=<version>); if so it downloads the payload over
//  HTTP, verifies the SHA-256, flashes the inactive app slot and reboots.
//  GoWater only serves files — the device decides when to pull, so no inbound
//  connection to the device is needed.
//
//  Two schedules: automatic (periodic, while AUTO is on) and manual
//  (`OTAPULL NOW`).  It runs in its own task: the main loop is blocked for up to
//  a second in the rule queue, which would stall an HTTP transfer.
//
//  Configuration (base URL, agent token, auto flag) lives in NVS namespace
//  "ota", set from the console (`OTAPULL ...`).
//
//  Safety: an update is skipped while a one-shot rule (HOT_WATER_BOOST /
//  LEGIONELLA) is running or the manual DEBUG_OVERRIDE owns the hardware, so a
//  reboot cannot drop an in-progress disinfection or a manual pot/relay setting.
// ───────────────────────────────────────────────────────────────────────────

class OtaClient final {
    public:
        static constexpr const char* DEFAULT_BASE_URL = "http://192.168.2.2:12189";
        static constexpr size_t URL_MAX = 160;
        static constexpr size_t TOKEN_MAX = 64;
        static constexpr size_t VERSION_MAX = 32;

        explicit OtaClient(RegisterImage& image) noexcept;
        ~OtaClient();

        OtaClient(const OtaClient&) = delete;
        OtaClient(OtaClient&&) = delete;
        OtaClient& operator=(const OtaClient&) = delete;
        OtaClient& operator=(OtaClient&&) = delete;

        // Load the persisted settings and start the serving task.
        void begin();

        const char* baseUrl() const { return _baseUrl; }
        const char* version() const { return FIRMWARE_VERSION; }
        bool autoEnabled() const { return _auto; }
        bool hasToken() const { return _token[0] != '\0'; }
        bool busy() const { return _busy; }
        const char* lastResult() const { return _lastResult; }

        // Persisted settings (empty base URL resets to DEFAULT_BASE_URL).
        bool setBaseUrl(const char* url);
        bool setToken(const char* token);
        void setAuto(bool enabled);

        // Ask the task to check for an update as soon as possible.
        void requestNow() { _requested = true; }

    private:
        static constexpr const char* NVS_NAMESPACE = "ota";
        static constexpr const char* NVS_KEY_URL = "url";
        static constexpr const char* NVS_KEY_TOKEN = "token";
        static constexpr const char* NVS_KEY_AUTO = "auto";

        static constexpr uint32_t CHECK_INTERVAL_MILLIS = 300000;   // auto: every 5 min
        static constexpr uint32_t REPORT_RETRY_MILLIS = 30000;
        static constexpr uint32_t IDLE_TICK_MILLIS = 1000;
        static constexpr uint32_t TASK_STACK = 8192;
        static constexpr uint32_t MAX_IMAGE_BYTES = 8u * 1024u * 1024u;

        static void taskEntry(void* context);
        void taskLoop();
        void loadPreferences();
        void reportOnce();
        bool updateBlocked() const;
        bool pollUpdateAndFlash();

        bool getJson(const String& path, String& body, int& statusCode);
        bool fetchLatest(String& version, String& url, String& sha256, int32_t& size);
        bool downloadAndFlash(const String& url, const String& expectedSha, int32_t expectedSize);
        bool postReport(const char* status, const char* message);

        RegisterImage& _image;
        Preferences _prefs;
        bool _nvsReady;
        char _baseUrl[URL_MAX + 1];
        char _token[TOKEN_MAX + 1];
        bool _auto;
        volatile bool _requested;
        volatile bool _busy;
        bool _taskStarted;
        bool _reported;
        bool _warnedNoLink;
        bool _reportFailed;
        uint32_t _lastCheck;
        uint32_t _lastReportAttempt;
        char _lastResult[48];
};
