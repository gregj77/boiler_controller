#include "OtaManager.h"

#include <ArduinoLog.h>
#include <ArduinoOTA.h>
#include <WiFi.h>
#include <cstring>

namespace {
    constexpr uint32_t TASK_TICK_MS = 15;      // how often ArduinoOTA.handle() runs
    constexpr uint32_t LINK_RETRY_MS = 500;    // wait between link checks while offline
    constexpr uint32_t TASK_STACK = 6144;
    constexpr UBaseType_t TASK_PRIORITY = 3;
}

OtaManager::OtaManager() noexcept
: _nvsReady(false)
, _password{}
, _armed(false)
, _taskStarted(false) {
    _password[0] = '\0';
}

OtaManager::~OtaManager() {
    if (_nvsReady) {
        _prefs.end();
        _nvsReady = false;
    }
}

void OtaManager::begin() {
    if (!_nvsReady && _prefs.begin(NVS_NAMESPACE, false)) {
        _nvsReady = true;
        // Guard with isKey(): reading an absent key logs an E-level error.
        if (_prefs.isKey(NVS_KEY_PASS)) {
            _prefs.getString(NVS_KEY_PASS, _password, sizeof(_password));
        }
    }

    Log.noticeln("[OTA] ArduinoOTA %s (reachable by IP, port 3232; password %s)",
                 _taskStarted ? "already running" : "starting",
                 hasPassword() ? "set" : "OPEN - set one with 'OTA <passphrase>'");

    if (_taskStarted) {
        return;
    }
    _taskStarted = true;
    xTaskCreate(OtaManager::taskEntry, "OtaTask", TASK_STACK, this, TASK_PRIORITY, nullptr);
}

void OtaManager::taskEntry(void* context) {
    static_cast<OtaManager*>(context)->taskLoop();
}

void OtaManager::taskLoop() {
    while (true) {
        if (WiFi.status() != WL_CONNECTED) {
            if (_armed) {
                disarm();
            }
            vTaskDelay(pdMS_TO_TICKS(LINK_RETRY_MS));
            continue;
        }

        if (!_armed) {
            arm();
        }
        if (_armed) {
            ArduinoOTA.handle();   // returns quickly; polls the UDP socket
        }
        vTaskDelay(pdMS_TO_TICKS(TASK_TICK_MS));
    }
}

void OtaManager::arm() {
    // NetworkManager already owns mDNS (see the header note).
    ArduinoOTA.setMdnsEnabled(false);

    if (hasPassword()) {
        ArduinoOTA.setPassword(_password);
    }
    ArduinoOTA.setHostname(HOSTNAME);
    ArduinoOTA.setRebootOnSuccess(true);

    ArduinoOTA.onStart([]() {
        Log.noticeln("[OTA] Update started");
    });
    ArduinoOTA.onProgress([](unsigned int done, unsigned int total) {
        Log.noticeln("[OTA] Progress: %u%%", total ? (done * 100u) / total : 0u);
    });
    ArduinoOTA.onEnd([]() {
        Log.noticeln("[OTA] Update finished - rebooting into the new image");
    });
    ArduinoOTA.onError([](ota_error_t error) {
        Log.errorln("[OTA] Update error code %u", static_cast<unsigned>(error));
    });

    ArduinoOTA.begin();
    _armed = true;
    Log.noticeln("[OTA] Listening on %s:%u", WiFi.localIP().toString().c_str(), 3232);
}

void OtaManager::disarm() {
    ArduinoOTA.end();
    _armed = false;
    Log.warningln("[OTA] WiFi link down - OTA server stopped (re-arms on reconnect)");
}

bool OtaManager::setPassword(const char* password) {
    const char* value = (password != nullptr) ? password : "";
    const size_t length = strlen(value);

    if (length > PASS_MAX) {
        Log.warningln("[OTA] Password rejected: %u bytes (max %u)",
                      static_cast<unsigned>(length), static_cast<unsigned>(PASS_MAX));
        return false;
    }

    if (_nvsReady) {
        if (length == 0) {
            _prefs.remove(NVS_KEY_PASS);
        } else {
            _prefs.putString(NVS_KEY_PASS, value);
        }
    } else {
        Log.warningln("[OTA] NVS unavailable - password kept in RAM only");
    }

    memcpy(_password, value, length);
    _password[length] = '\0';

    Log.noticeln("[OTA] Password %s - takes effect on the next reboot",
                 (length == 0) ? "cleared" : "stored");
    return true;
}
