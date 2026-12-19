#include "NetworkConfig.h"
#include <ArduinoLog.h>
#include <cstdio>
#include <cstring>

namespace {
    // Copy `source` into the fixed-size buffer, NUL-terminated.  `capacity` is
    // the usable size (buffer size minus the terminator).
    void copyBounded(char* destination, size_t capacity, const char* source) {
        if (capacity == 0) {
            return;
        }
        const size_t length = (source != nullptr) ? strlen(source) : 0;
        const size_t copied = (length < capacity) ? length : capacity;
        memcpy(destination, source != nullptr ? source : "", copied);
        destination[copied] = '\0';
    }
}

NetworkConfig::NetworkConfig() noexcept
: _nvsReady(false)
, _revision(0)
, _ssid{}
, _passphrase{}
, _enabled(false) {}

NetworkConfig::~NetworkConfig() {
    if (_nvsReady) {
        _prefs.end();
    }
}

void NetworkConfig::begin() {
    if (_nvsReady) {
        return;
    }

    if (!_prefs.begin(NVS_NAMESPACE, false)) {
        Log.errorln("[NETCFG] Cannot open NVS namespace '%s' - credentials will not persist",
                    NVS_NAMESPACE);
        return;
    }
    _nvsReady = true;

    // Guard with isKey(): Preferences::getString() logs an ESP-IDF E-level error when
    // the key is absent, which would look like a failure on every first boot.
    if (_prefs.isKey(NVS_KEY_SSID)) {
        _prefs.getString(NVS_KEY_SSID, _ssid, sizeof(_ssid));
    }
    if (_prefs.isKey(NVS_KEY_PASS)) {
        _prefs.getString(NVS_KEY_PASS, _passphrase, sizeof(_passphrase));
    }
    _enabled = _prefs.getBool(NVS_KEY_ENABLED, false);

    // The SSID is not a secret; the passphrase never reaches the log.
    Log.noticeln("[NETCFG] Loaded: enabled=%s ssid='%s' passphrase=%s",
                 _enabled ? "yes" : "no",
                 _ssid,
                 hasPassphrase() ? "set" : "empty");
}

bool NetworkConfig::set(const char* ssid, const char* passphrase) {
    const char* newSsid = (ssid != nullptr) ? ssid : "";
    const char* newPassphrase = (passphrase != nullptr) ? passphrase : "";

    const size_t ssidLength = strlen(newSsid);
    const size_t passphraseLength = strlen(newPassphrase);

    if (ssidLength == 0 || ssidLength > SSID_MAX) {
        Log.warningln("[NETCFG] Rejected SSID: %u bytes (allowed 1..%u)",
                      static_cast<unsigned>(ssidLength), static_cast<unsigned>(SSID_MAX));
        return false;
    }
    if (passphraseLength > PASS_MAX) {
        Log.warningln("[NETCFG] Rejected passphrase: %u bytes (max %u)",
                      static_cast<unsigned>(passphraseLength), static_cast<unsigned>(PASS_MAX));
        return false;
    }

    if (_nvsReady) {
        _prefs.putString(NVS_KEY_SSID, newSsid);
        _prefs.putString(NVS_KEY_PASS, newPassphrase);
    } else {
        Log.warningln("[NETCFG] NVS unavailable - credentials kept in RAM only");
    }

    copyBounded(_ssid, SSID_MAX, newSsid);
    copyBounded(_passphrase, PASS_MAX, newPassphrase);
    ++_revision;

    Log.noticeln("[NETCFG] Stored credentials for SSID '%s' (passphrase %s)",
                 _ssid, hasPassphrase() ? "set" : "empty");
    return true;
}

void NetworkConfig::clear() {
    if (_nvsReady) {
        _prefs.remove(NVS_KEY_SSID);
        _prefs.remove(NVS_KEY_PASS);
        _prefs.putBool(NVS_KEY_ENABLED, false);
    }

    _ssid[0] = '\0';
    _passphrase[0] = '\0';
    _enabled = false;
    ++_revision;

    Log.noticeln("[NETCFG] Credentials cleared, network link disabled");
}

void NetworkConfig::setEnabled(bool enabled) {
    _enabled = enabled;
    if (_nvsReady) {
        _prefs.putBool(NVS_KEY_ENABLED, enabled);
    }
    ++_revision;
    Log.noticeln("[NETCFG] Network link %s", enabled ? "enabled" : "disabled");
}
