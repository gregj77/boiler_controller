#pragma once

#include <Arduino.h>
#include <functional>

#include "CommsWatchdog.h"
#include "NetworkStatus.h"
#include "TransportMode.h"

class NetworkConfig;
class OtaManager;
class OtaClient;

// ───────────────────────────────────────────────────────────────────────────
//  NativeConsole
//
//  Line-based command console.  It is the protocol on the RS485 UART when the
//  transport mode is `serial` (holding register 300 = 1), and it is also what
//  the USB debug console (UART0) speaks — in *every* transport mode, which
//  makes UART0 the escape hatch back to Modbus.
//
//  The class owns no transport state: the current mode and the "switch the
//  transport" action are injected, so ModbusDriver stays the single owner of
//  the UART and there is no dependency cycle.
//
//  Lines are ASCII, terminated by LF or CRLF, case-insensitive for the command
//  word only (an SSID / passphrase is passed through verbatim).
// ───────────────────────────────────────────────────────────────────────────

class NativeConsole final {
    public:
        using ModeProvider = std::function<TransportMode()>;
        using ModeSwitchCallback = std::function<void(TransportMode)>;
        // Live WiFi link state (never persisted) — supplied by NetworkManager.
        using NetworkStatusProvider = std::function<NetworkStatus()>;

        NativeConsole(NetworkConfig& networkConfig,
                      ModeProvider modeProvider,
                      ModeSwitchCallback switchTransport,
                      NetworkStatusProvider networkStatus,
                      CommsWatchdog& watchdog,
                      OtaManager& ota,
                      OtaClient& otaClient) noexcept;
        ~NativeConsole() = default;

        NativeConsole(const NativeConsole&) = delete;
        NativeConsole(NativeConsole&&) = delete;
        NativeConsole& operator=(const NativeConsole&) = delete;
        NativeConsole& operator=(NativeConsole&&) = delete;

        void begin();

        // Assemble bytes from `in` into lines and dispatch them; every reply is
        // written to `out`.  Non-blocking — returns immediately when nothing is
        // waiting.
        void poll(Stream& in, Print& out);

        // Dispatch one complete line (no CR/LF).  Shared by poll() and by any
        // other byte source.
        void feedLine(const char* line, Print& out);

    private:
        static constexpr size_t LINE_CAPACITY = 160;
        static constexpr size_t TOKEN_CAPACITY = 32;

        void handleMode(const char* arguments, Print& out);
        void handleWifi(const char* arguments, Print& out);
        void handleWatchdog(const char* arguments, Print& out);
        void handleOta(const char* arguments, Print& out);
        void handleOtaPull(const char* arguments, Print& out);
        void handleNet(Print& out) const;
        void handleInfo(Print& out) const;
        void handleHelp(Print& out) const;
        void printWifiStatus(Print& out) const;

        // Live link state, or a neutral fallback when nothing supplied it.
        NetworkStatus networkStatus() const;

        static void trimTrailing(char* text);
        static const char* skipSpaces(const char* text);
        // Copy the next space-delimited token into `token`, upper-cased.
        static const char* readToken(const char* text, char* token, size_t capacity);

        NetworkConfig& _networkConfig;
        ModeProvider _modeProvider;
        ModeSwitchCallback _switchTransport;
        NetworkStatusProvider _networkStatus;
        CommsWatchdog& _watchdog;
        OtaManager& _ota;
        OtaClient& _otaClient;

        char _line[LINE_CAPACITY + 1];
        size_t _lineLength;
        bool _overflowed;
};
