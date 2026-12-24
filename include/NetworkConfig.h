#pragma once

#include <Arduino.h>
#include <Preferences.h>

// ───────────────────────────────────────────────────────────────────────────
//  NetworkConfig
//
//  WiFi credentials + on/off flag for the network link, persisted in their own
//  NVS namespace.
//
//  Deliberately NOT part of ParameterRegistry: the registry models 16-bit
//  numeric parameters with a min/max range, and an SSID / passphrase does not
//  fit that model (64 bytes would be 32 registers each, and the addressing
//  scheme allows at most 8 registers per group).  See README, "Why the WiFi
//  credentials are not Modbus registers".
//
//  The values are written by the native serial console (see NativeConsole):
//
//      WIFI SET <ssid> <passphrase>
//      WIFI CLEAR
//      WIFI ON | WIFI OFF
//
//  Storing them is all this class does — the WiFi stack itself is a separate
//  step, and reads these values through the getters below.
// ───────────────────────────────────────────────────────────────────────────

class NetworkConfig final {
    public:
        static constexpr size_t SSID_MAX = 32;   // 802.11 SSID limit (bytes)
        static constexpr size_t PASS_MAX = 63;   // WPA2-PSK limit (8…63 in use)

        NetworkConfig() noexcept;
        ~NetworkConfig();

        NetworkConfig(const NetworkConfig&) = delete;
        NetworkConfig(NetworkConfig&&) = delete;
        NetworkConfig& operator=(const NetworkConfig&) = delete;
        NetworkConfig& operator=(NetworkConfig&&) = delete;

        // Open NVS and load the persisted credentials.  Safe to call twice.
        void begin();

        // Validate + persist.  Returns false — leaving the stored values
        // untouched — when the SSID is empty or longer than SSID_MAX, or the
        // passphrase is longer than PASS_MAX.  An empty passphrase means an
        // open network.
        bool set(const char* ssid, const char* passphrase);

        // Forget the credentials and disable the link.
        void clear();

        void setEnabled(bool enabled);
        bool enabled() const { return _enabled; }

        // Bumped on every change that affects what the link should do, so a
        // consumer (NetworkManager) can notice a change without being called
        // through a callback chain.
        uint32_t revision() const { return _revision; }

        const char* ssid() const { return _ssid; }
        const char* passphrase() const { return _passphrase; }
        bool hasCredentials() const { return _ssid[0] != '\0'; }
        bool hasPassphrase() const { return _passphrase[0] != '\0'; }

    private:
        static constexpr const char* NVS_NAMESPACE = "net_cfg";
        static constexpr const char* NVS_KEY_SSID = "ssid";
        static constexpr const char* NVS_KEY_PASS = "pass";
        static constexpr const char* NVS_KEY_ENABLED = "enabled";

        Preferences _prefs;
        bool _nvsReady;
        uint32_t _revision;
        char _ssid[SSID_MAX + 1];
        char _passphrase[PASS_MAX + 1];
        bool _enabled;
};
