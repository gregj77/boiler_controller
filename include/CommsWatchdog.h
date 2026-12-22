#pragma once

#include <Arduino.h>
#include <Preferences.h>

// ───────────────────────────────────────────────────────────────────────────
//  CommsWatchdog — restart the controller if no Modbus master has read it for
//  N minutes.  Two behaviours, chosen from the console:
//
//    Once    (WATCHDOG ONCE)    arms on the first served read; a master that
//                               disappears costs EXACTLY ONE reboot, after which
//                               the device stays up and keeps heating.
//    Repeat  (WATCHDOG <min>)   the clock runs from boot; while nothing reads the
//                               device it restarts every <min> minutes, for as
//                               long as the silence lasts.  The next interval
//                               starts at boot, so retries can never be tighter
//                               than the configured timeout (no boot loop).
//
//  OFF by default; both modes are configured from the console, never from the
//  register map (same reasoning as the WiFi credentials).
//
//  Only a *served* Modbus TCP request counts as a heartbeat (a read or a write).  The RS485 bus also
//  carries the energy meters' traffic, so "any frame on the wire" would keep the
//  watchdog alive forever — the RTU path is therefore not a heartbeat.
//
//  A restart is not a shutdown: the persisted rule policy is restored and the
//  boiler is driven again within a couple of seconds.
//
//  This is NOT a hang watchdog.  A wedged task also stops serving frames, but
//  for a different reason and with a different cure (esp_task_wdt).
// ───────────────────────────────────────────────────────────────────────────
//
//  This is NOT a hang watchdog.  A wedged task also stops serving frames, but
//  for a different reason and with a different cure (esp_task_wdt).
// ───────────────────────────────────────────────────────────────────────────

class CommsWatchdog final {
    public:
        // How the watchdog behaves once enabled.
        enum class Mode : uint8_t {
            Off = 0,      // disabled
            Once = 1,     // arms on the first served read; at most ONE reboot per silence
            Repeat = 2,   // the clock runs from boot; reboots every <timeout> while silent
        };

        static constexpr uint32_t DEFAULT_TIMEOUT_MINUTES = 60;
        static constexpr uint32_t MIN_TIMEOUT_MINUTES = 5;
        static constexpr uint32_t MAX_TIMEOUT_MINUTES = 1440;

        CommsWatchdog() noexcept;
        ~CommsWatchdog();

        CommsWatchdog(const CommsWatchdog&) = delete;
        CommsWatchdog(CommsWatchdog&&) = delete;
        CommsWatchdog& operator=(const CommsWatchdog&) = delete;
        CommsWatchdog& operator=(CommsWatchdog&&) = delete;

        // Load the persisted settings.  Call once during setup.
        void begin();

        // A read was served: note the time.  Cheap, callable from any task.
        void heartbeat() noexcept;

        // Call from the main loop; restarts the board when the link stays silent.
        void loop();

        void setMode(Mode mode);
        void setTimeoutMinutes(uint32_t minutes);

        Mode mode() const noexcept { return _mode; }
        bool enabled() const noexcept { return _mode != Mode::Off; }
        // True when the timer is actually running (always, in Repeat mode).
        bool armed() const noexcept { return (_mode == Mode::Repeat) || _contacted; }
        uint32_t timeoutMinutes() const noexcept { return _timeoutMinutes; }
        uint32_t minutesSinceHeartbeat() const;
        const char* modeName() const;

    private:
        static constexpr const char* NVS_NAMESPACE = "comms_wd";
        static constexpr const char* NVS_KEY_MODE = "mode";
        static constexpr const char* NVS_KEY_MINUTES = "minutes";
        // Legacy key from the first revision (bool).  Read once so an existing
        // "enabled" flag migrates to Once instead of silently switching off.
        static constexpr const char* NVS_KEY_ENABLED_LEGACY = "enabled";

        static uint32_t clampMinutes(uint32_t minutes);
        static Mode clampMode(uint8_t raw);
        void persist();

        Preferences _prefs;
        bool _nvsReady;
        Mode _mode;
        uint32_t _timeoutMinutes;
        bool _contacted;
        uint32_t _lastHeartbeat;
};