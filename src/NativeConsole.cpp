#include "NativeConsole.h"
#include "NetworkConfig.h"
#include "OtaManager.h"
#include "OtaClient.h"
#include "FirmwareVersion.h"

#include <ArduinoLog.h>
#include <cctype>
#include <cstdlib>
#include <cstring>
#include <utility>

namespace {
    char upperCase(char value) {
        return static_cast<char>(toupper(static_cast<unsigned char>(value)));
    }

    bool isSpace(char value) {
        return value == ' ' || value == '\t';
    }
}

NativeConsole::NativeConsole(NetworkConfig& networkConfig,
                             ModeProvider modeProvider,
                             ModeSwitchCallback switchTransport,
                             NetworkStatusProvider networkStatus,
                             CommsWatchdog& watchdog,
                             OtaManager& ota,
                             OtaClient& otaClient) noexcept
: _networkConfig(networkConfig)
, _modeProvider(std::move(modeProvider))
, _switchTransport(std::move(switchTransport))
, _networkStatus(std::move(networkStatus))
, _watchdog(watchdog)
, _ota(ota)
, _otaClient(otaClient)
, _line{}
, _lineLength(0)
, _overflowed(false) {}

void NativeConsole::begin() {
    Log.noticeln("[CONSOLE] Native serial console ready - send 'HELP' for the command list");
}

void NativeConsole::poll(Stream& in, Print& out) {
    while (in.available() > 0) {
        const int raw = in.read();
        if (raw < 0) {
            break;
        }

        const char character = static_cast<char>(raw);

        // CR, LF and CRLF all terminate a line: Windows terminals differ in what they
        // actually send (PuTTY a bare CR, PlatformIO's monitor a bare LF, and
        // "Both NL & CR" sends CRLF).
        if (character != '\r' && character != '\n') {
            if (_lineLength < LINE_CAPACITY) {
                _line[_lineLength++] = character;
            } else {
                _overflowed = true;         // keep draining until the terminator
            }
            continue;
        }

        _line[_lineLength] = '\0';
        const bool overflowed = _overflowed;
        const bool empty = (_lineLength == 0);
        _lineLength = 0;
        _overflowed = false;

        if (overflowed) {
            out.println("ERR line-too-long");
            continue;
        }
        if (empty) {
            continue;                       // blank line, or the LF half of a CRLF
        }

        feedLine(_line, out);
    }
}

void NativeConsole::feedLine(const char* line, Print& out) {
    if (line == nullptr) {
        return;
    }

    // Work on a copy: the caller's buffer may be a member that the next poll
    // round reuses.
    char buffer[LINE_CAPACITY + 1];
    strncpy(buffer, line, LINE_CAPACITY);
    buffer[LINE_CAPACITY] = '\0';
    trimTrailing(buffer);

    const char* cursor = skipSpaces(buffer);
    if (*cursor == '\0') {
        return;
    }

    char command[TOKEN_CAPACITY];
    const char* arguments = readToken(cursor, command, sizeof(command));

    if (strcmp(command, "PING") == 0) {
        out.println("PONG");
    } else if (strcmp(command, "HELP") == 0 || strcmp(command, "?") == 0) {
        handleHelp(out);
    } else if (strcmp(command, "INFO") == 0) {
        handleInfo(out);
    } else if (strcmp(command, "MODE?") == 0) {
        out.print("MODE=");
        out.println(transportModeName(_modeProvider ? _modeProvider() : TransportMode::Modbus));
    } else if (strcmp(command, "MODE") == 0) {
        handleMode(arguments, out);
    } else if (strcmp(command, "WIFI?") == 0) {
        printWifiStatus(out);
    } else if (strcmp(command, "NET?") == 0) {
        handleNet(out);
    } else if (strcmp(command, "WATCHDOG?") == 0) {
        handleWatchdog("", out);
    } else if (strcmp(command, "WATCHDOG") == 0) {
        handleWatchdog(arguments, out);
    } else if (strcmp(command, "WIFI") == 0) {
        handleWifi(arguments, out);
    } else if (strcmp(command, "OTA") == 0) {
        handleOta(arguments, out);
    } else if (strcmp(command, "OTAPULL") == 0) {
        handleOtaPull(arguments, out);
    } else if (strcmp(command, "VERSION") == 0) {
        out.print("VERSION firmware=");
        out.println(_otaClient.version());
    } else if (strcmp(command, "REBOOT") == 0) {
        out.println("OK rebooting");
        out.flush();
        delay(50);
        ESP.restart();
    } else {
        out.print("ERR unknown-command ");
        out.println(command);
    }
}

void NativeConsole::handleMode(const char* arguments, Print& out) {
    char target[TOKEN_CAPACITY];
    readToken(arguments, target, sizeof(target));

    if (strcmp(target, "MODBUS") == 0) {
        // Answer first, then switch: once the port is back on Modbus RTU this
        // console is gone from the stream.
        out.println("OK switching-to-modbus");
        out.flush();
        if (_switchTransport) {
            _switchTransport(TransportMode::Modbus);
        }
        return;
    }

    if (strcmp(target, "SERIAL") == 0) {
        out.println("OK switching-to-serial");
        out.flush();
        if (_switchTransport) {
            _switchTransport(TransportMode::Serial);
        }
        return;
    }

    out.println("ERR usage: MODE MODBUS | MODE SERIAL | MODE?");
}

void NativeConsole::handleWifi(const char* arguments, Print& out) {
    char subCommand[TOKEN_CAPACITY];
    const char* rest = readToken(arguments, subCommand, sizeof(subCommand));

    if (subCommand[0] == '\0') {
        printWifiStatus(out);
        return;
    }

    if (strcmp(subCommand, "SET") == 0) {
        // The SSID ends at the first space (it may not contain one); the
        // passphrase is the remainder of the line, so it *may* contain spaces.
        char ssid[NetworkConfig::SSID_MAX + 1];
        size_t ssidLength = 0;
        while (*rest != '\0' && !isSpace(*rest) && ssidLength < NetworkConfig::SSID_MAX) {
            ssid[ssidLength++] = *rest++;
        }
        ssid[ssidLength] = '\0';

        const bool ssidTooLong = (*rest != '\0' && !isSpace(*rest));
        if (ssidLength == 0 || ssidTooLong) {
            out.println("ERR usage: WIFI SET <ssid(1..32, no spaces)> <passphrase>");
            return;
        }

        const char* passphrase = skipSpaces(rest);
        if (_networkConfig.set(ssid, passphrase)) {
            out.println("OK");
        } else {
            out.println("ERR invalid-credentials");
        }
        return;
    }

    if (strcmp(subCommand, "CLEAR") == 0) {
        _networkConfig.clear();
        out.println("OK");
        return;
    }

    if (strcmp(subCommand, "ON") == 0) {
        _networkConfig.setEnabled(true);
        out.println("OK");
        return;
    }

    if (strcmp(subCommand, "OFF") == 0) {
        _networkConfig.setEnabled(false);
        out.println("OK");
        return;
    }

    out.print("ERR unknown-wifi-command ");
    out.println(subCommand);
}

NetworkStatus NativeConsole::networkStatus() const {
    if (_networkStatus) {
        return _networkStatus();
    }

    // Nothing supplied the live state -> report the stored intent only.
    NetworkStatus fallback;
    fallback.state = _networkConfig.enabled() ? "unknown" : "disabled";
    fallback.address = "0.0.0.0";
    fallback.host = "-";
    fallback.rssi = 0;
    return fallback;
}

void NativeConsole::handleWatchdog(const char* arguments, Print& out) {
    char action[TOKEN_CAPACITY];
    readToken(arguments, action, sizeof(action));

    if (action[0] == '\0') {
        out.print("WATCHDOG mode=");
        out.print(_watchdog.modeName());
        out.print(" timeout=");
        out.print(_watchdog.timeoutMinutes());
        out.print("min armed=");
        out.print(_watchdog.armed() ? 1 : 0);
        out.print(" silent=");
        out.print(_watchdog.minutesSinceHeartbeat());
        out.println("min");
        return;
    }

    if (strcmp(action, "OFF") == 0) {
        _watchdog.setMode(CommsWatchdog::Mode::Off);
        out.println("OK");
        return;
    }

    if (strcmp(action, "ONCE") == 0) {
        _watchdog.setMode(CommsWatchdog::Mode::Once);
        out.println("OK");
        return;
    }

    if (strcmp(action, "REPEAT") == 0) {
        _watchdog.setMode(CommsWatchdog::Mode::Repeat);
        out.println("OK");
        return;
    }

    // A bare number is the common case: repeat every <minutes> while silent.
    char* end = nullptr;
    const unsigned long minutes = strtoul(action, &end, 10);
    if (end == action || *end != '\0' || minutes == 0) {
        out.println("ERR usage: WATCHDOG | WATCHDOG <min> (repeat) | WATCHDOG ONCE | REPEAT | OFF");
        return;
    }

    _watchdog.setTimeoutMinutes(static_cast<uint32_t>(minutes));
    _watchdog.setMode(CommsWatchdog::Mode::Repeat);
    out.print("OK mode=repeat timeout=");
    out.print(_watchdog.timeoutMinutes());
    out.println("min");
}

void NativeConsole::handleOta(const char* arguments, Print& out) {
    char action[TOKEN_CAPACITY];
    readToken(arguments, action, sizeof(action));

    if (action[0] == '\0' || strcmp(action, "?") == 0) {
        out.print("OTA password=");
        out.println(_ota.hasPassword() ? "set" : "empty");
        return;
    }

    if (strcmp(action, "CLEAR") == 0) {
        _ota.clearPassword();
        out.println("OK");
        return;
    }

    // Anything after the keyword is the literal passphrase (spaces allowed, case kept).
    const char* passphrase = skipSpaces(arguments);
    if (_ota.setPassword(passphrase)) {
        out.println("OK reboot-to-apply");
    } else {
        out.println("ERR password-too-long");
    }
}

void NativeConsole::handleOtaPull(const char* arguments, Print& out) {
    char action[TOKEN_CAPACITY];
    const char* rest = readToken(arguments, action, sizeof(action));

    if (action[0] == '\0' || strcmp(action, "?") == 0) {
        out.print("OTAPULL url=");
        out.print(_otaClient.baseUrl());
        out.print(" token=");
        out.print(_otaClient.hasToken() ? "set" : "empty");
        out.print(" auto=");
        out.print(_otaClient.autoEnabled() ? "on" : "off");
        out.print(" version=");
        out.print(_otaClient.version());
        out.print(" last=");
        out.println(_otaClient.lastResult());
        return;
    }

    if (strcmp(action, "URL") == 0) {
        const char* url = skipSpaces(rest);
        if (url[0] == '\0') {
            out.print("OTAPULL url=");
            out.println(_otaClient.baseUrl());
            return;
        }
        out.println(_otaClient.setBaseUrl(url) ? "OK" : "ERR invalid-url");
        return;
    }

    if (strcmp(action, "TOKEN") == 0) {
        out.println(_otaClient.setToken(skipSpaces(rest)) ? "OK" : "ERR token-too-long");
        return;
    }

    if (strcmp(action, "AUTO") == 0) {
        char value[TOKEN_CAPACITY];
        readToken(rest, value, sizeof(value));
        if (strcmp(value, "ON") == 0) {
            _otaClient.setAuto(true);
            out.println("OK auto=on");
            return;
        }
        if (strcmp(value, "OFF") == 0) {
            _otaClient.setAuto(false);
            out.println("OK auto=off");
            return;
        }
        out.println("ERR usage: OTAPULL AUTO ON|OFF");
        return;
    }

    if (strcmp(action, "NOW") == 0) {
        if (_otaClient.busy()) {
            out.println("ERR busy");
            return;
        }
        _otaClient.requestNow();
        out.println("OK pull-requested");
        return;
    }

    out.println("ERR usage: OTAPULL [? | URL <base> | TOKEN <token> | AUTO ON|OFF | NOW]");
}

void NativeConsole::handleNet(Print& out) const {
    const NetworkStatus status = networkStatus();
    out.print("NET state=");
    out.print(status.state);
    out.print(" ip=");
    out.print(status.address);
    out.print(" rssi=");
    out.print(status.rssi);
    out.print(" host=");
    out.println(status.host);
}

void NativeConsole::handleInfo(Print& out) const {
    const NetworkStatus status = networkStatus();
    out.print("INFO device=boiler_controller firmware=");
    out.print(FIRMWARE_VERSION);
    out.print(" mode=");
    out.print(transportModeName(_modeProvider ? _modeProvider() : TransportMode::Modbus));
    out.print(" ssid=");
    out.print(_networkConfig.hasCredentials() ? _networkConfig.ssid() : "-");
    out.print(" net=");
    out.print(status.state);
    out.print(" ip=");
    out.println(status.address);
}

void NativeConsole::printWifiStatus(Print& out) const {
    const NetworkStatus status = networkStatus();
    out.print("WIFI ssid=");
    out.print(_networkConfig.hasCredentials() ? _networkConfig.ssid() : "-");
    out.print(" passphrase=");
    out.print(_networkConfig.hasPassphrase() ? "set" : "empty");
    out.print(" enabled=");
    out.print(_networkConfig.enabled() ? 1 : 0);
    out.print(" state=");
    out.print(status.state);
    out.print(" ip=");
    out.print(status.address);
    out.print(" rssi=");
    out.println(status.rssi);
}

void NativeConsole::handleHelp(Print& out) const {
    out.println("OK commands:");
    out.println("  PING                   -> PONG");
    out.println("  INFO                   -> device / transport / network summary");
    out.println("  MODE?                  -> MODE=modbus|serial");
    out.println("  MODE MODBUS            -> RS485 port back to Modbus RTU");
    out.println("  MODE SERIAL            -> RS485 port to this console");
    out.println("  WIFI?                  -> stored credentials + live link state");
    out.println("  WIFI SET <ssid> <pw>   -> store WiFi credentials (SSID without spaces)");
    out.println("  WIFI CLEAR             -> forget the credentials");
    out.println("  WIFI ON | WIFI OFF     -> enable / disable the network link");
    out.println("  NET?                   -> live link: state, ip, rssi, mdns host");
    out.println("  WATCHDOG [<min>|ONCE|REPEAT|OFF]");
    out.println("                         -> restart if no Modbus read; <min> implies REPEAT");
    out.println("  OTA <passphrase>       -> set the OTA update password (reboot to apply)");
    out.println("  OTA | OTA CLEAR        -> show / clear the OTA (push) password");
    out.println("  OTAPULL                -> GoWater pull-OTA status (url, token, auto, version)");
    out.println("  OTAPULL URL <base>     -> agent base URL, e.g. http://192.168.2.2:12189");
    out.println("  OTAPULL TOKEN <token>  -> agent token (empty clears it)");
    out.println("  OTAPULL AUTO ON|OFF    -> periodic automatic update check");
    out.println("  OTAPULL NOW            -> check and update immediately");
    out.println("  VERSION                -> firmware version");
    out.println("  REBOOT                 -> restart the controller");
}

void NativeConsole::trimTrailing(char* text) {
    size_t length = strlen(text);
    while (length > 0) {
        const char last = text[length - 1];
        if (last != ' ' && last != '\t' && last != '\r' && last != '\n') {
            break;
        }
        text[--length] = '\0';
    }
}

const char* NativeConsole::skipSpaces(const char* text) {
    if (text == nullptr) {
        return "";
    }
    while (isSpace(*text)) {
        ++text;
    }
    return text;
}

const char* NativeConsole::readToken(const char* text, char* token, size_t capacity) {
    const char* cursor = skipSpaces(text);
    if (token == nullptr || capacity == 0) {
        return cursor;
    }

    size_t length = 0;
    while (*cursor != '\0' && !isSpace(*cursor)) {
        if (length < capacity - 1) {
            token[length++] = upperCase(*cursor);
        }
        ++cursor;
    }
    token[length] = '\0';

    return skipSpaces(cursor);
}
