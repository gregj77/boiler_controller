#include "ConsoleProtocol.h"
#include "NetworkConfig.h"

#include <utility>

ConsoleProtocol::ConsoleProtocol(NetworkConfig& networkConfig, ModeProvider modeProvider,
                                 NetworkStatusProvider networkStatus,
                                 CommsWatchdog& watchdog, OtaManager& ota,
                                 OtaClient& otaClient) noexcept
: _console(networkConfig,
           std::move(modeProvider),
           [this](TransportMode mode) { _pending = protocolForMode(mode); },
           std::move(networkStatus),
           watchdog,
           ota,
           otaClient)
, _pending(SerialProtocolId::None) {}

void ConsoleProtocol::begin() {
    _console.begin();
}

void ConsoleProtocol::onSerialData(Stream& in, Print& out) {
    _console.poll(in, out);
}

SerialProtocolId ConsoleProtocol::pendingSwitch() {
    return _pending;
}

void ConsoleProtocol::onActivate() {
    // A request that has already been honoured must not fire again.
    _pending = SerialProtocolId::None;
}

void ConsoleProtocol::onDeactivate() {
    _pending = SerialProtocolId::None;
}
