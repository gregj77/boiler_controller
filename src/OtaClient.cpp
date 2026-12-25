#include "OtaClient.h"

#include "RegisterImage.h"
#include "RegisterMap.h"

#include <ArduinoLog.h>
#include <HTTPClient.h>
#include <Update.h>
#include <WiFi.h>
#include <cstdio>
#include <cstring>
#include <mbedtls/sha256.h>

namespace {
    // Tiny extractor for the flat JSON GoWater's agent API returns.  The shape is
    // fixed by our own service, so a full parser would be overkill — and this
    // keeps ArduinoJson (a new dependency) out of the firmware.
    bool jsonString(const String& json, const char* key, char* out, size_t capacity) {
        String needle = "\"";
        needle += key;
        needle += "\"";

        int at = json.indexOf(needle);
        if (at < 0) {
            return false;
        }
        at = json.indexOf(':', at + needle.length());
        if (at < 0) {
            return false;
        }
        ++at;
        while (at < static_cast<int>(json.length()) &&
               (json.charAt(at) == ' ' || json.charAt(at) == '\t')) {
            ++at;
        }
        if (at >= static_cast<int>(json.length()) || json.charAt(at) != '"') {
            return false;
        }
        ++at;
        const int end = json.indexOf('"', at);
        if (end < 0) {
            return false;
        }
        size_t length = static_cast<size_t>(end - at);
        if (length > capacity - 1) {
            length = capacity - 1;
        }
        for (size_t index = 0; index < length; ++index) {
            out[index] = json.charAt(at + index);
        }
        out[length] = '\0';
        return true;
    }

    bool jsonInt(const String& json, const char* key, int32_t& value) {
        String needle = "\"";
        needle += key;
        needle += "\"";
        int at = json.indexOf(needle);
        if (at < 0) {
            return false;
        }
        at = json.indexOf(':', at + needle.length());
        if (at < 0) {
            return false;
        }
        value = static_cast<int32_t>(json.substring(at + 1).toInt());
        return true;
    }

    void toHex(const uint8_t* digest, size_t length, char* out) {
        static const char* digits = "0123456789abcdef";
        for (size_t index = 0; index < length; ++index) {
            out[index * 2] = digits[(digest[index] >> 4) & 0x0F];
            out[index * 2 + 1] = digits[digest[index] & 0x0F];
        }
        out[length * 2] = '\0';
    }
}

OtaClient::OtaClient(RegisterImage& image) noexcept
: _image(image)
, _nvsReady(false)
, _baseUrl{}
, _token{}
, _auto(false)
, _requested(false)
, _busy(false)
, _taskStarted(false)
, _reported(false)
, _warnedNoLink(false)
, _reportFailed(false)
, _lastCheck(0)
, _lastReportAttempt(0)
, _lastResult{} {
    _baseUrl[0] = '\0';
    _token[0] = '\0';
    _lastResult[0] = '\0';
    strncpy(_baseUrl, DEFAULT_BASE_URL, URL_MAX);
    _baseUrl[URL_MAX] = '\0';
}

OtaClient::~OtaClient() {
    if (_nvsReady) {
        _prefs.end();
        _nvsReady = false;
    }
}

void OtaClient::loadPreferences() {
    if (!_nvsReady && _prefs.begin(NVS_NAMESPACE, false)) {
        _nvsReady = true;
        // Guard with isKey(): reading an absent key logs an E-level error.
        if (_prefs.isKey(NVS_KEY_URL)) {
            _prefs.getString(NVS_KEY_URL, _baseUrl, sizeof(_baseUrl));
        }
        if (_prefs.isKey(NVS_KEY_TOKEN)) {
            _prefs.getString(NVS_KEY_TOKEN, _token, sizeof(_token));
        }
        _auto = _prefs.getBool(NVS_KEY_AUTO, false);
    }
}

void OtaClient::begin() {
    loadPreferences();

    Log.noticeln("[OTA] Pull client %s (url=%s token=%s auto=%s version=%s)",
                 _taskStarted ? "already started" : "starting",
                 _baseUrl, hasToken() ? "set" : "empty", _auto ? "on" : "off",
                 FIRMWARE_VERSION);

    if (_taskStarted) {
        return;
    }
    _taskStarted = true;
    xTaskCreate(OtaClient::taskEntry, "OtaPull", TASK_STACK, this, 3, nullptr);
}

void OtaClient::taskEntry(void* context) {
    static_cast<OtaClient*>(context)->taskLoop();
}

void OtaClient::taskLoop() {
    for (;;) {
        if (WiFi.status() != WL_CONNECTED) {
            if (!_warnedNoLink) {
                _warnedNoLink = true;
                Log.noticeln("[OTA] Waiting for the WiFi link before any GoWater request");
            }
            vTaskDelay(pdMS_TO_TICKS(IDLE_TICK_MILLIS));
            continue;
        }
        if (_warnedNoLink) {
            _warnedNoLink = false;
            Log.noticeln("[OTA] WiFi link up - GoWater OTA %s", _auto ? "auto checks armed" : "ready");
        }

        reportOnce();

        const uint32_t now = millis();
        const bool due = _auto && (now - _lastCheck >= CHECK_INTERVAL_MILLIS);
        if ((_requested || due) && !_busy) {
            const bool manual = _requested;
            _requested = false;
            _lastCheck = now;
            _busy = true;
            Log.noticeln("[OTA] Checking %s for updates (%s, running %s)",
                         _baseUrl, manual ? "manual" : "automatic", FIRMWARE_VERSION);
            pollUpdateAndFlash();
            Log.noticeln("[OTA] Check finished: %s", _lastResult);
            _busy = false;
        }

        vTaskDelay(pdMS_TO_TICKS(IDLE_TICK_MILLIS));
    }
}

// Tell GoWater which version just came up. This is what closes the loop after a
// successful update: the device reboots, then reports the new version.
void OtaClient::reportOnce() {
    if (_reported || !hasToken()) {
        return;
    }

    const uint32_t now = millis();
    if (_lastReportAttempt != 0 && (now - _lastReportAttempt) < REPORT_RETRY_MILLIS) {
        return;
    }
    _lastReportAttempt = now;

    if (postReport("booted", nullptr)) {
        _reported = true;
        _reportFailed = false;
        Log.noticeln("[OTA] Reported firmware %s to GoWater", FIRMWARE_VERSION);
    } else if (!_reportFailed) {
        _reportFailed = true;
        Log.warningln("[OTA] Could not report to GoWater yet - retrying every %u s",
                      static_cast<unsigned>(REPORT_RETRY_MILLIS / 1000));
    }
}

bool OtaClient::postReport(const char* status, const char* message) {
    WiFiClient client;
    HTTPClient http;
    http.setTimeout(10000);

    const String url = String(_baseUrl) + "/agent/v1/report";
    if (!http.begin(client, url)) {
        return false;
    }
    http.addHeader("Content-Type", "application/json");
    http.addHeader("X-Agent-Token", _token);

    String body = String("{\"version\":\"") + FIRMWARE_VERSION + "\",\"status\":\"";
    body += (status != nullptr) ? status : "unknown";
    body += "\"";
    if (message != nullptr && message[0] != '\0') {
        body += ",\"message\":\"";
        body += message;
        body += "\"";
    }
    body += "}";

    const int code = http.POST(body);
    http.end();
    return code == 204 || code == 200;
}

bool OtaClient::getJson(const String& path, String& body, int& statusCode) {
    WiFiClient client;
    HTTPClient http;
    http.setTimeout(10000);

    if (!http.begin(client, path)) {
        return false;
    }
    http.addHeader("X-Agent-Token", _token);
    statusCode = http.GET();
    if (statusCode == 200) {
        body = http.getString();
    }
    http.end();
    return true;
}

bool OtaClient::updateBlocked() const {
    // Rule bits (README §rules): 1<<2 HotWaterBoost, 1<<3 Legionella,
    // 1<<7 DebugRule (the manual override).
    constexpr uint16_t HOT_WATER_BOOST_BIT = 1u << 2;
    constexpr uint16_t LEGIONELLA_BIT = 1u << 3;
    constexpr uint16_t DEBUG_OVERRIDE_BIT = 1u << 7;

    const uint16_t running = _image.readInput(registermap::RUNNING_RULES_MASK_REGISTER);
    const uint16_t enabled = _image.readInput(registermap::ENABLED_RULES_MASK_REGISTER);

    return (running & (HOT_WATER_BOOST_BIT | LEGIONELLA_BIT)) != 0
        || (enabled & DEBUG_OVERRIDE_BIT) != 0;
}

bool OtaClient::fetchLatest(String& version, String& url, String& sha256, int32_t& size) {
    const String path = String(_baseUrl) + "/agent/v1/update?current=" + FIRMWARE_VERSION;

    String body;
    int code = 0;
    if (!getJson(path, body, code)) {
        snprintf(_lastResult, sizeof(_lastResult), "unreachable");
        Log.errorln("[OTA] Cannot reach the agent at %s", _baseUrl);
        return false;
    }
    if (code == 204) {
        snprintf(_lastResult, sizeof(_lastResult), "up-to-date");
        Log.noticeln("[OTA] Up to date: %s is the newest published image", FIRMWARE_VERSION);
        return false;
    }
    if (code == 401) {
        snprintf(_lastResult, sizeof(_lastResult), "check-http-401");
        Log.errorln("[OTA] Agent rejected the token (HTTP 401) - check 'OTAPULL TOKEN'");
        return false;
    }
    if (code == 404) {
        snprintf(_lastResult, sizeof(_lastResult), "check-http-404");
        Log.errorln("[OTA] Agent API not found (HTTP 404) - is GoWater running the OTA image?");
        return false;
    }
    if (code != 200) {
        snprintf(_lastResult, sizeof(_lastResult), "check-http-%d", code);
        Log.warningln("[OTA] Update check failed with HTTP %d", code);
        return false;
    }

    char buffer[URL_MAX];
    if (!jsonString(body, "version", buffer, VERSION_MAX)) {
        snprintf(_lastResult, sizeof(_lastResult), "bad-response");
        Log.errorln("[OTA] Agent response has no version field");
        return false;
    }
    version = buffer;

    if (!jsonString(body, "url", buffer, sizeof(buffer))) {
        snprintf(_lastResult, sizeof(_lastResult), "bad-response");
        Log.errorln("[OTA] Agent response has no url field");
        return false;
    }
    url = buffer;

    char digest[65];
    sha256 = jsonString(body, "sha256", digest, sizeof(digest)) ? String(digest) : String();

    size = -1;
    jsonInt(body, "size", size);
    return true;
}

bool OtaClient::downloadAndFlash(const String& url, const String& expectedSha, int32_t expectedSize) {
    WiFiClient client;
    HTTPClient http;
    http.setTimeout(15000);

    if (!http.begin(client, url)) {
        snprintf(_lastResult, sizeof(_lastResult), "begin-failed");
        return false;
    }
    http.addHeader("X-Agent-Token", _token);

    const int code = http.GET();
    if (code != 200) {
        snprintf(_lastResult, sizeof(_lastResult), "download-http-%d", code);
        http.end();
        return false;
    }

    int length = http.getSize();
    if (length <= 0) {
        length = expectedSize;
    }
    if (length <= 0 || static_cast<uint32_t>(length) > MAX_IMAGE_BYTES) {
        snprintf(_lastResult, sizeof(_lastResult), "bad-size");
        http.end();
        return false;
    }

    Log.noticeln("[OTA] Downloading %s (%d bytes)", url.c_str(), length);

    if (!Update.begin(static_cast<size_t>(length))) {
        snprintf(_lastResult, sizeof(_lastResult), "no-space");
        Log.errorln("[OTA] Cannot start the update: %s", Update.errorString());
        http.end();
        return false;
    }

    mbedtls_sha256_context sha;
    mbedtls_sha256_init(&sha);
    (void) mbedtls_sha256_starts_ret(&sha, 0);

    WiFiClient* stream = http.getStreamPtr();
    const size_t total = static_cast<size_t>(length);
    uint8_t buffer[1024];
    size_t written = 0;
    size_t nextProgressLog = total / 10;   // roughly ten progress lines per image
    bool failed = false;

    while (written < total) {
        const size_t available = stream->available();
        if (available == 0) {
            if (!http.connected()) {
                break;
            }
            delay(2);
            continue;
        }
        const size_t toRead = (available < sizeof(buffer)) ? available : sizeof(buffer);
        const size_t read = stream->readBytes(buffer, toRead);
        if (read == 0) {
            delay(2);
            continue;
        }
        (void) mbedtls_sha256_update_ret(&sha, buffer, read);
        if (Update.write(buffer, read) != read) {
            snprintf(_lastResult, sizeof(_lastResult), "write-failed");
            Log.errorln("[OTA] Flash write failed: %s", Update.errorString());
            failed = true;
            break;
        }
        written += read;
        if (nextProgressLog > 0 && written >= nextProgressLog) {
            nextProgressLog += total / 10;
            Log.noticeln("[OTA] Download %u%% (%u/%u bytes)",
                         static_cast<unsigned>(written * 100 / total),
                         static_cast<unsigned>(written), static_cast<unsigned>(total));
        }
    }
    http.end();

    uint8_t hash[32];
    (void) mbedtls_sha256_finish_ret(&sha, hash);
    mbedtls_sha256_free(&sha);

    if (failed) {
        Update.abort();
        return false;
    }
    if (written != static_cast<size_t>(length)) {
        snprintf(_lastResult, sizeof(_lastResult), "truncated");
        Update.abort();
        return false;
    }

    char hex[65];
    toHex(hash, sizeof(hash), hex);
    if (expectedSha.length() == 64) {
        if (!expectedSha.equalsIgnoreCase(hex)) {
            snprintf(_lastResult, sizeof(_lastResult), "sha-mismatch");
            Log.errorln("[OTA] SHA-256 mismatch (expected %s, got %s) - image rejected",
                        expectedSha.c_str(), hex);
            Update.abort();
            return false;
        }
        Log.noticeln("[OTA] SHA-256 verified (%s)", hex);
    } else {
        Log.warningln("[OTA] Agent published no SHA-256 - flashing without an integrity check");
    }

    if (!Update.end()) {
        snprintf(_lastResult, sizeof(_lastResult), "update-failed");
        Log.errorln("[OTA] Cannot finalise the update: %s", Update.errorString());
        return false;
    }
    snprintf(_lastResult, sizeof(_lastResult), "flashed");
    return true;
}

bool OtaClient::pollUpdateAndFlash() {
    if (!hasToken()) {
        snprintf(_lastResult, sizeof(_lastResult), "no-token");
        Log.warningln("[OTA] No agent token configured - set it with 'OTAPULL TOKEN <token>'");
        return false;
    }
    if (updateBlocked()) {
        snprintf(_lastResult, sizeof(_lastResult), "deferred-heating");
        Log.warningln("[OTA] Pull skipped: a one-shot rule or the debug override owns the hardware");
        return false;
    }

    String version;
    String url;
    String sha;
    int32_t size = -1;
    if (!fetchLatest(version, url, sha, size)) {
        return false;
    }

    Log.noticeln("[OTA] Update %s available (%d bytes)", version.c_str(), static_cast<int>(size));
    if (!downloadAndFlash(url, sha, size)) {
        Log.errorln("[OTA] Update failed: %s", _lastResult);
        return false;
    }

    Log.noticeln("[OTA] Flashed %s - rebooting into the new image", version.c_str());
    delay(200);
    ESP.restart();
    return true;
}

bool OtaClient::setBaseUrl(const char* url) {
    String value = (url != nullptr) ? String(url) : String();
    value.trim();
    value.replace(" ", "");
    if (value.length() == 0) {
        value = DEFAULT_BASE_URL;
    }
    while (value.endsWith("/")) {
        value.remove(value.length() - 1);
    }

    if (!value.startsWith("http://") && !value.startsWith("https://")) {
        Log.warningln("[OTA] Base URL rejected: must start with http:// or https://");
        return false;
    }
    if (value.length() > URL_MAX) {
        Log.warningln("[OTA] Base URL rejected: %u bytes (max %u)",
                      static_cast<unsigned>(value.length()), static_cast<unsigned>(URL_MAX));
        return false;
    }

    strncpy(_baseUrl, value.c_str(), URL_MAX);
    _baseUrl[URL_MAX] = '\0';
    if (_nvsReady) {
        _prefs.putString(NVS_KEY_URL, _baseUrl);
    }
    Log.noticeln("[OTA] Pull base URL set to %s", _baseUrl);
    return true;
}

bool OtaClient::setToken(const char* token) {
    const char* value = (token != nullptr) ? token : "";
    const size_t length = strlen(value);
    if (length > TOKEN_MAX) {
        Log.warningln("[OTA] Agent token rejected: %u bytes (max %u)",
                      static_cast<unsigned>(length), static_cast<unsigned>(TOKEN_MAX));
        return false;
    }

    strncpy(_token, value, TOKEN_MAX);
    _token[TOKEN_MAX] = '\0';
    if (_nvsReady) {
        if (length == 0) {
            _prefs.remove(NVS_KEY_TOKEN);
        } else {
            _prefs.putString(NVS_KEY_TOKEN, value);
        }
    }
    Log.noticeln("[OTA] Agent token %s", (length == 0) ? "cleared" : "set");
    return true;
}

void OtaClient::setAuto(bool enabled) {
    _auto = enabled;
    if (_nvsReady) {
        _prefs.putBool(NVS_KEY_AUTO, enabled);
    }
    Log.noticeln("[OTA] Automatic pull updates %s", enabled ? "enabled" : "disabled");
}
