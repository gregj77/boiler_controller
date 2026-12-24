#pragma once

#include <Arduino.h>
#include <WiFi.h>

#include "NetworkConfig.h"
#include "NetworkStatus.h"

// ───────────────────────────────────────────────────────────────────────────
//  NetworkManager
//
//  The WiFi station.  It reads NetworkConfig (stored credentials + the on/off
//  flag), keeps the link up and reports the live state through status().
//
//  Reconnection is NOT event-callback driven: loop() polls WiFi.status() (it is
//  called from the main loop, ~1 Hz) and a watchdog re-issues WiFi.begin() when
//  the link is down.  That keeps the code independent of the WiFiEvent API,
//  which differs between arduino-esp32 releases.
//
//  Changes made from the console (`WIFI SET`, `WIFI ON/OFF`, `WIFI CLEAR`) are
//  noticed through NetworkConfig::revision(), so no callback has to be threaded
//  through the console.
// ───────────────────────────────────────────────────────────────────────────

class NetworkManager final {
    public:
        static constexpr const char* HOST_NAME = "watertank";
        static constexpr const char* HOST_FQDN = "watertank.local";
        static constexpr uint32_t WATCHDOG_INTERVAL_MILLIS = 5000;

        explicit NetworkManager(NetworkConfig& config) noexcept;
        ~NetworkManager() = default;

        NetworkManager(const NetworkManager&) = delete;
        NetworkManager(NetworkManager&&) = delete;
        NetworkManager& operator=(const NetworkManager&) = delete;
        NetworkManager& operator=(NetworkManager&&) = delete;

        void begin();
        void loop();

        NetworkStatus status() const;

    private:
        void apply();
        void connect();
        void disconnect();
        void onConnected();
        void onLost();

        NetworkConfig& _config;
        uint32_t _appliedRevision;
        uint32_t _lastWatchdog;
        uint32_t _attempts;
        bool _connected;
        bool _mdnsStarted;
        wl_status_t _lastState;
        char _address[16];
};
