#pragma once

#include <Arduino.h>
#include <functional>

#include "NativeConsole.h"
#include "SerialProtocol.h"
#include "TransportMode.h"

class NetworkConfig;
class OtaManager;
class OtaClient;

// ───────────────────────────────────────────────────────────────────────────
//  ConsoleProtocol
//
//  The native serial console exposed as a SerialProtocol strategy.  It adds no
//  behaviour of its own: a `MODE …` line only *records* a switch request
//  (NativeConsole writes its acknowledgement first), and SerialProtocolManager
//  turns that request into the actual hand-over of the port.
// ───────────────────────────────────────────────────────────────────────────

class ConsoleProtocol final : public ISerialProtocol {
    public:
        using ModeProvider = std::function<TransportMode()>;
        using NetworkStatusProvider = NativeConsole::NetworkStatusProvider;

        ConsoleProtocol(NetworkConfig& networkConfig, ModeProvider modeProvider,
                        NetworkStatusProvider networkStatus, CommsWatchdog& watchdog,
                        OtaManager& ota, OtaClient& otaClient) noexcept;
        ~ConsoleProtocol() override = default;

        ConsoleProtocol(const ConsoleProtocol&) = delete;
        ConsoleProtocol(ConsoleProtocol&&) = delete;
        ConsoleProtocol& operator=(const ConsoleProtocol&) = delete;
        ConsoleProtocol& operator=(ConsoleProtocol&&) = delete;

        void begin();

        SerialProtocolId id() const override { return SerialProtocolId::Console; }

        void onSerialData(Stream& in, Print& out) override;
        void onActivate() override;
        void onDeactivate() override;

        SerialProtocolId pendingSwitch() override;

    private:
        NativeConsole _console;
        SerialProtocolId _pending;
};
