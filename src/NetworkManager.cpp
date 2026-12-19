#include "NetworkManager.h"

#include <ArduinoLog.h>
#include <ESPmDNS.h>
#include <WiFi.h>

#include <cstring>

namespace {
    constexpr const char* NO_ADDRESS = "0.0.0.0";

    void setAddress(char* destination, size_t capacity, const char* source) {
        strncpy(destination, source, capacity - 1);
        destination[capacity - 1] = '\0';
    }

    // Human-readable reason, so the log answers "why didn't it connect?" and not
    // just "it didn't".
    const char* statusText(wl_status_t status) {
        switch (status) {
            case WL_IDLE_STATUS:     return "idle (no attempt in flight)";
            case WL_NO_SSID_AVAIL:   return "SSID not found (wrong name, out of range, or 5 GHz-only AP)";
            case WL_SCAN_COMPLETED:  return "scan completed";
            case WL_CONNECTED:       return "connected";
            case WL_CONNECT_FAILED:  return "authentication failed (check the passphrase)";
            case WL_CONNECTION_LOST: return "connection lost";
            case WL_DISCONNECTED:    return "disconnected (no reply from the AP)";
            default:                 return "unknown";
        }
    }
}

NetworkManager::NetworkManager(NetworkConfig& config) noexcept
: _config(config)
, _appliedRevision(0)
, _lastWatchdog(0)
, _attempts(0)
, _connected(false)
, _mdnsStarted(false)
, _lastState(WL_IDLE_STATUS)
, _address{} {
    setAddress(_address, sizeof(_address), NO_ADDRESS);
}

void NetworkManager::begin() {
    // The stored credentials decide what happens at boot.
    apply();
}

void NetworkManager::apply() {
    _appliedRevision = _config.revision();

    if (!_config.enabled()) {
        Log.noticeln("[NET] Link disabled - staying offline");
        disconnect();
        return;
    }
    if (!_config.hasCredentials()) {
        Log.warningln("[NET] Link enabled but no credentials - use 'WIFI SET <ssid> <passphrase>'");
        disconnect();
        return;
    }

    connect();
}

void NetworkManager::connect() {
    WiFi.mode(WIFI_STA);
    WiFi.setHostname(HOST_NAME);
    WiFi.setAutoReconnect(true);

    ++_attempts;
    _lastState = WL_IDLE_STATUS;

    Log.noticeln("[NET] Connecting to SSID '%s' (passphrase %s) - attempt %u, station MAC %s",
                 _config.ssid(),
                 _config.hasPassphrase() ? "set" : "empty/open",
                 static_cast<unsigned>(_attempts),
                 WiFi.macAddress().c_str());

    WiFi.begin(_config.ssid(), _config.passphrase());
    _lastWatchdog = millis();
}

void NetworkManager::disconnect() {
    // Keep the credentials in the driver (eraseap = false): they live in our own
    // NVS namespace and are the source of truth.
    WiFi.disconnect(true, false);

    if (_mdnsStarted) {
        MDNS.end();
        _mdnsStarted = false;
    }
    if (_connected) {
        Log.noticeln("[NET] Link down");
        _connected = false;
    }
    setAddress(_address, sizeof(_address), NO_ADDRESS);
}

void NetworkManager::onConnected() {
    _connected = true;
    _attempts = 0;

    const IPAddress local = WiFi.localIP();
    setAddress(_address, sizeof(_address), local.toString().c_str());

    Log.noticeln("[NET] Connected to SSID '%s' (BSSID %s, RSSI %d dBm)",
                 _config.ssid(), WiFi.BSSIDstr().c_str(), static_cast<int>(WiFi.RSSI()));
    Log.noticeln("[NET] Address: ip %s mask %s, gateway %s, dns %s",
                 _address,
                 WiFi.subnetMask().toString().c_str(),
                 WiFi.gatewayIP().toString().c_str(),
                 WiFi.dnsIP().toString().c_str());

    if (!_mdnsStarted) {
        if (MDNS.begin(HOST_NAME)) {
            _mdnsStarted = true;
            Log.noticeln("[NET] mDNS responder up as %s", HOST_FQDN);
        } else {
            Log.warningln("[NET] mDNS responder failed to start");
        }
    }
}

void NetworkManager::onLost() {
    _connected = false;
    setAddress(_address, sizeof(_address), NO_ADDRESS);

    // The responder is bound to the old address; it is restarted on reconnect.
    if (_mdnsStarted) {
        MDNS.end();
        _mdnsStarted = false;
    }

    Log.warningln("[NET] Connection lost (%s)", statusText(WiFi.status()));
}

void NetworkManager::loop() {
    if (_config.revision() != _appliedRevision) {
        Log.noticeln("[NET] Configuration changed - re-applying");
        apply();
        return;
    }

    if (!_config.enabled() || !_config.hasCredentials()) {
        return;
    }

    const wl_status_t state = WiFi.status();

    if (state == WL_CONNECTED) {
        if (!_connected) {
            onConnected();
        }
        return;
    }

    if (_connected) {
        onLost();
    }

    // Report every *change* of the driver state once, so the log carries the reason
    // instead of repeating "not connected" every tick.
    if (state != _lastState) {
        _lastState = state;
        Log.warningln("[NET] Link state: %s", statusText(state));
    }

    // Do not fight an attempt that is still running.
    if (state == WL_IDLE_STATUS) {
        return;
    }

    if (millis() - _lastWatchdog < WATCHDOG_INTERVAL_MILLIS) {
        return;
    }

    _lastWatchdog = millis();
    Log.warningln("[NET] Retrying (attempt %u, reason: %s)",
                  static_cast<unsigned>(_attempts + 1), statusText(state));
    connect();
}

NetworkStatus NetworkManager::status() const {
    NetworkStatus result;
    result.host = HOST_FQDN;
    result.address = _address;
    result.rssi = 0;

    if (!_config.enabled()) {
        result.state = "disabled";
        return result;
    }
    if (!_config.hasCredentials()) {
        result.state = "idle";
        return result;
    }

    switch (WiFi.status()) {
        case WL_CONNECTED:
            result.state = "connected";
            result.rssi = WiFi.RSSI();
            break;
        case WL_NO_SSID_AVAIL:
            result.state = "no-ssid";
            break;
        case WL_CONNECT_FAILED:
            result.state = "auth-failed";
            break;
        case WL_CONNECTION_LOST:
            result.state = "lost";
            break;
        case WL_DISCONNECTED:
            result.state = "disconnected";
            break;
        default:
            result.state = "connecting";
            break;
    }
    return result;
}
