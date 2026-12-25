#include "BootValidator.h"

#include <ArduinoLog.h>
#include <esp_ota_ops.h>

namespace {
    const char* describeState(esp_ota_img_states_t state) {
        switch (state) {
            case ESP_OTA_IMG_NEW:            return "new";
            case ESP_OTA_IMG_PENDING_VERIFY: return "pending-verify";
            case ESP_OTA_IMG_VALID:          return "valid";
            case ESP_OTA_IMG_INVALID:        return "invalid";
            case ESP_OTA_IMG_ABORTED:        return "aborted";
            case ESP_OTA_IMG_UNDEFINED:      return "undefined";
            default:                         return "unknown";
        }
    }
}

BootValidator::BootValidator() noexcept
: _checked(false)
, _awaiting(false)
, _confirmed(false)
, _startedAt(0)
, _stateName("unknown") {}

void BootValidator::begin() {
    _checked = false;
    _awaiting = false;
    _confirmed = false;
    _stateName = "unknown";

    const esp_partition_t* running = esp_ota_get_running_partition();
    if (running == nullptr) {
        Log.warningln("[OTA] Running partition unknown - rollback confirmation disabled");
        _checked = true;
        return;
    }

    esp_ota_img_states_t state = ESP_OTA_IMG_UNDEFINED;
    const esp_err_t err = esp_ota_get_state_partition(running, &state);
    if (err != ESP_OK) {
        Log.warningln("[OTA] Image state unavailable (err %d) - nothing to confirm", static_cast<int>(err));
        _checked = true;
        return;
    }

    _stateName = describeState(state);
    if (state == ESP_OTA_IMG_PENDING_VERIFY) {
        _awaiting = true;
        _startedAt = millis();
        Log.warningln("[OTA] Image '%s' is pending verification: confirming in %u s (a reset before that rolls back)",
                      running->label, static_cast<unsigned>(HEALTH_WINDOW_MILLIS / 1000));
    } else {
        Log.noticeln("[OTA] Image '%s' state=%s (no verification needed)", running->label, _stateName);
    }
}

void BootValidator::loop() {
    if (_checked || !_awaiting) {
        return;
    }
    if (millis() - _startedAt < HEALTH_WINDOW_MILLIS) {
        return;
    }

    const esp_err_t err = esp_ota_mark_app_valid_cancel_rollback();
    if (err == ESP_OK) {
        _confirmed = true;
        Log.noticeln("[OTA] Image confirmed valid - rollback cancelled");
    } else {
        Log.errorln("[OTA] Could not confirm the image (err %d)", static_cast<int>(err));
    }
    _checked = true;
}
