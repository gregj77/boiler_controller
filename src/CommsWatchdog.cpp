#include "CommsWatchdog.h"

#include <ArduinoLog.h>

namespace {
    constexpr uint32_t MILLIS_PER_MINUTE = 60UL * 1000UL;
    // Small grace period so the log line actually leaves UART0 before the restart.
    constexpr uint32_t RESTART_GRACE_MILLIS = 250;
}

CommsWatchdog::CommsWatchdog() noexcept
: _nvsReady(false)
, _mode(Mode::Off)
, _timeoutMinutes(DEFAULT_TIMEOUT_MINUTES)
, _contacted(false)
, _lastHeartbeat(0) {}

CommsWatchdog::~CommsWatchdog() {
    if (_nvsReady) {
        _prefs.end();
    }
}

uint32_t CommsWatchdog::clampMinutes(uint32_t minutes) {
    if (minutes < MIN_TIMEOUT_MINUTES) {
        return MIN_TIMEOUT_MINUTES;
    }
    if (minutes > MAX_TIMEOUT_MINUTES) {
        return MAX_TIMEOUT_MINUTES;
    }
    return minutes;
}

CommsWatchdog::Mode CommsWatchdog::clampMode(uint8_t raw) {
    switch (raw) {
        case static_cast<uint8_t>(Mode::Once):
            return Mode::Once;
        case static_cast<uint8_t>(Mode::Repeat):
            return Mode::Repeat;
        default:
            return Mode::Off;
    }
}

const char* CommsWatchdog::modeName() const {
    switch (_mode) {
        case Mode::Once:
            return "once";
        case Mode::Repeat:
            return "repeat";
        default:
            return "off";
    }
}

void CommsWatchdog::begin() {
    if (_prefs.begin(NVS_NAMESPACE, false)) {
        _nvsReady = true;
        _mode = clampMode(_prefs.getUChar(NVS_KEY_MODE, static_cast<uint8_t>(Mode::Off)));
        _timeoutMinutes = clampMinutes(_prefs.getUInt(NVS_KEY_MINUTES, DEFAULT_TIMEOUT_MINUTES));

        // Migrate the first revision's boolean "enabled" flag, so an existing
        // setting becomes Once instead of silently switching the watchdog off.
        if (_mode == Mode::Off && _prefs.getBool(NVS_KEY_ENABLED_LEGACY, false)) {
            _mode = Mode::Once;
            _prefs.putUChar(NVS_KEY_MODE, static_cast<uint8_t>(_mode));
            _prefs.remove(NVS_KEY_ENABLED_LEGACY);
        }
    } else {
        Log.errorln("[WATCHDOG] Cannot open NVS namespace '%s' - staying off, nothing persisted",
                    NVS_NAMESPACE);
    }

    // The clock starts at boot.  In Repeat mode a board whose master is already
    // gone therefore restarts on schedule instead of instantly, and after every
    // restart the next interval begins right here - so retries can never be
    // tighter than the configured timeout.
    _contacted = false;
    _lastHeartbeat = millis();

    Log.noticeln("[WATCHDOG] Comms watchdog %s, timeout %u min%s",
                 modeName(), static_cast<unsigned>(_timeoutMinutes),
                 (_mode == Mode::Repeat) ? " (repeats until a master reads the device)" : "");
}

void CommsWatchdog::heartbeat() noexcept {
    _contacted = true;
    _lastHeartbeat = millis();
}

void CommsWatchdog::loop() {
    if (_mode == Mode::Off) {
        return;
    }
    // Once mode waits for the first served read before it starts guarding.
    if (_mode == Mode::Once && !_contacted) {
        return;
    }

    const uint32_t timeoutMillis = _timeoutMinutes * MILLIS_PER_MINUTE;
    if ((millis() - _lastHeartbeat) < timeoutMillis) {
        return;
    }

    Log.errorln("[WATCHDOG] No Modbus read for %u min - restarting (%s)",
                static_cast<unsigned>(_timeoutMinutes),
                (_mode == Mode::Repeat)
                    ? "repeat mode: restarts again after the next interval"
                    : "once mode: does not re-arm until a master reads the device");
    delay(RESTART_GRACE_MILLIS);
    ESP.restart();
}

void CommsWatchdog::setMode(Mode mode) {
    _mode = mode;
    if (mode != Mode::Off) {
        // (Re)start the interval, so configuring the watchdog never fires at once.
        _lastHeartbeat = millis();
    }
    persist();
    Log.noticeln("[WATCHDOG] Comms watchdog %s (timeout %u min)",
                 modeName(), static_cast<unsigned>(_timeoutMinutes));
}

void CommsWatchdog::setTimeoutMinutes(uint32_t minutes) {
    _timeoutMinutes = clampMinutes(minutes);
    // A fresh interval, otherwise lowering the timeout below the elapsed silence
    // would restart the board in the same second the command was typed.
    _lastHeartbeat = millis();
    persist();
    Log.noticeln("[WATCHDOG] Timeout set to %u min", static_cast<unsigned>(_timeoutMinutes));
}

uint32_t CommsWatchdog::minutesSinceHeartbeat() const {
    if (_mode == Mode::Off) {
        return 0;
    }
    if (_mode == Mode::Once && !_contacted) {
        return 0;
    }
    return (millis() - _lastHeartbeat) / MILLIS_PER_MINUTE;
}

void CommsWatchdog::persist() {
    if (!_nvsReady) {
        return;
    }
    _prefs.putUChar(NVS_KEY_MODE, static_cast<uint8_t>(_mode));
    _prefs.putUInt(NVS_KEY_MINUTES, _timeoutMinutes);
}