// ===========================================================================
//  eModbus feasibility spike
//
//  Three questions, one sketch:
//    1. ModbusServerRTU on UART2 with a *software* DE/RE pin (GPIO 18) — the
//       main firmware uses the ESP32's hardware RS485 half-duplex mode, so
//       this proves eModbus's approach is viable on the very same wiring.
//    2. ModbusServerWiFi serving port 502 over the WiFi we already set up.
//    3. ONE worker set backing BOTH transports — no second register bank and
//       no "readInputRegister" bridge, which is the whole migration question.
//
//  The served data is synthetic but shaped like the real status payload, so
//  tools/modbustcp_probe.ps1 prints something recognisable
//  ("reg0 top : status 3, 45.6 C") and RTU/TCP can be compared field by field.
//
//  WiFi credentials are read from the SAME NVS namespace the main firmware
//  uses (net_cfg / ssid / pass) — nothing to edit here, just flash this over a
//  board that was already configured with `WIFI SET`.
// ===========================================================================

#include <Arduino.h>
#include <Preferences.h>
#include <WiFi.h>

#include "ModbusServerRTU.h"
#include "ModbusServerWiFi.h"

namespace {

    constexpr uint8_t SLAVE_ID = 77;
    constexpr uint8_t RX_PIN = 16;
    constexpr uint8_t TX_PIN = 17;
    constexpr uint8_t DIR_PIN = 18;          // RS485 DE/RE, driven in software
    constexpr uint32_t BAUD_RATE = 9600;
    constexpr uint16_t TCP_PORT = 502;
    constexpr uint32_t RTU_TIMEOUT_MS = 1000;
    constexpr uint32_t REPORT_INTERVAL_MS = 5000;

    constexpr const char* NVS_NAMESPACE = "net_cfg";
    constexpr const char* NVS_KEY_SSID = "ssid";
    constexpr const char* NVS_KEY_PASS = "pass";

    constexpr uint8_t MAX_WORDS = 125;
    constexpr uint16_t HOLDING_LAST = 400;   // covers 256/257 (debug) and 300 (transport)

    ModbusServerRTU rtuServer(RTU_TIMEOUT_MS, DIR_PIN);
    ModbusServerWiFi tcpServer;

    uint32_t holdingReads = 0;
    uint32_t lastReport = 0;

    // ── Synthetic register image ────────────────────────────────────────────
    // Input registers mirror the real WATER_TANK_STATUS payload, so the probe's
    // decode is meaningful even though the values are made up.
    uint16_t spikeInput(uint16_t address) {
        switch (address) {
            case 0: return 30456;   // status 3 (High),   45.6 C
            case 1: return 20381;   // status 2 (Medium), 38.1 C
            case 2: return 0;       // heat-pump relay off
            case 3: return 0x5A5A;  // setpoint 90 / given 90 (idle snapshot)
            default: return 0;      // progress, request count, masks, states
        }
    }

    uint16_t spikeHolding(uint16_t address) {
        switch (address) {
            case 256: return 232;   // debug pot step (compiled default)
            case 257: return 0;     // debug relay
            case 300: return 0;     // transport mode: 0 = Modbus RTU
            default: return 0;
        }
    }

    // Shared implementation of FC 03 / FC 04 for both transports.
    ModbusMessage serveRead(ModbusMessage request, uint16_t lastAddress,
                            uint16_t (*lookup)(uint16_t)) {
        uint16_t address = 0;
        uint16_t words = 0;
        request.get(2, address);
        request.get(4, words);

        ModbusMessage response;

        if (words == 0 || words > MAX_WORDS || address > lastAddress ||
            static_cast<uint32_t>(address) + words - 1 > lastAddress) {
            response.setError(request.getServerID(), request.getFunctionCode(),
                              ILLEGAL_DATA_ADDRESS);
            return response;
        }

        response.add(request.getServerID(), request.getFunctionCode(),
                     static_cast<uint8_t>(words * 2));
        for (uint16_t index = 0; index < words; ++index) {
            response.add(lookup(static_cast<uint16_t>(address + index)));
        }
        return response;
    }

    ModbusMessage workerReadInput(ModbusMessage request) {
        return serveRead(request, 27, &spikeInput);
    }

    ModbusMessage workerReadHolding(ModbusMessage request) {
        ++holdingReads;                       // proves the reply is live, not canned
        return serveRead(request, HOLDING_LAST, &spikeHolding);
    }

    // ── WiFi credentials out of the firmware's own NVS ──────────────────────
    bool loadCredentials(char* ssid, size_t ssidCapacity, char* pass, size_t passCapacity) {
        Preferences prefs;
        if (!prefs.begin(NVS_NAMESPACE, true)) {          // read-only
            return false;
        }

        ssid[0] = '\0';
        pass[0] = '\0';

        // isKey() first: getString() logs an E-level error for a missing key.
        const bool haveSsid = prefs.isKey(NVS_KEY_SSID);
        if (haveSsid) {
            prefs.getString(NVS_KEY_SSID, ssid, ssidCapacity);
        }
        if (prefs.isKey(NVS_KEY_PASS)) {
            prefs.getString(NVS_KEY_PASS, pass, passCapacity);
        }
        prefs.end();

        return haveSsid && (ssid[0] != '\0');
    }

}  // namespace

void setup() {
    Serial.begin(115200);
    delay(300);
    Serial.println();
    Serial.println("[SPIKE] eModbus probe - RTU + TCP over ONE worker set");

    // ── RTU server first: it must not depend on WiFi ────────────────────────
    RTUutils::prepareHardwareSerial(Serial2);
    Serial2.begin(BAUD_RATE, SERIAL_8N1, RX_PIN, TX_PIN);

    rtuServer.registerWorker(SLAVE_ID, READ_INPUT_REGISTER, &workerReadInput);
    rtuServer.registerWorker(SLAVE_ID, READ_HOLD_REGISTER, &workerReadHolding);
    rtuServer.begin(Serial2, 1);                      // task on core 1

    Serial.printf("[SPIKE] RTU: slave %u, %u baud, RX %u TX %u DE/RE %u (software), core 1\n",
                  SLAVE_ID, static_cast<unsigned>(BAUD_RATE), RX_PIN, TX_PIN, DIR_PIN);

    // ── WiFi credentials out of the main firmware's NVS ─────────────────────
    char ssid[65] = {0};
    char passphrase[65] = {0};
    if (!loadCredentials(ssid, sizeof(ssid), passphrase, sizeof(passphrase))) {
        Serial.println("[SPIKE] no credentials in NVS 'net_cfg' -> TCP server NOT started");
        Serial.println("[SPIKE] run the main firmware once and do: WIFI SET <ssid> <pass>, WIFI ON");
        return;                                       // RTU keeps running
    }

    Serial.printf("[SPIKE] connecting to SSID '%s' ...\n", ssid);
    WiFi.mode(WIFI_STA);
    WiFi.setHostname("watertank-spike");
    WiFi.begin(ssid, passphrase);

    const uint32_t deadline = millis() + 20000;
    while (WiFi.status() != WL_CONNECTED && millis() < deadline) {
        delay(250);
        Serial.print('.');
    }
    Serial.println();

    if (WiFi.status() != WL_CONNECTED) {
        Serial.printf("[SPIKE] WiFi FAILED (status %d) -> TCP NOT started, RTU keeps running\n",
                      static_cast<int>(WiFi.status()));
        return;
    }

    Serial.printf("[SPIKE] WiFi up: ip %s rssi %d dBm\n",
                  WiFi.localIP().toString().c_str(), static_cast<int>(WiFi.RSSI()));

    // ── TCP server over the SAME worker set ─────────────────────────────────
    tcpServer.registerWorker(SLAVE_ID, READ_INPUT_REGISTER, &workerReadInput);
    tcpServer.registerWorker(SLAVE_ID, READ_HOLD_REGISTER, &workerReadHolding);

    if (tcpServer.start(TCP_PORT, 2, 20000, 0)) {     // port, maxClients, timeout, core 0
        Serial.printf("[SPIKE] TCP: listening on %s:%u (core 0), unit id %u\n",
                      WiFi.localIP().toString().c_str(), TCP_PORT, SLAVE_ID);
    } else {
        Serial.println("[SPIKE] TCP server FAILED to start");
    }
}

void loop() {
    const uint32_t now = millis();
    if (now - lastReport < REPORT_INTERVAL_MS) {
        delay(50);
        return;
    }
    lastReport = now;

    Serial.printf("[SPIKE] rtu msg/err %u/%u   tcp msg/err %u/%u   holding reads %u\n",
                  static_cast<unsigned>(rtuServer.getMessageCount()),
                  static_cast<unsigned>(rtuServer.getErrorCount()),
                  static_cast<unsigned>(tcpServer.getMessageCount()),
                  static_cast<unsigned>(tcpServer.getErrorCount()),
                  static_cast<unsigned>(holdingReads));
}

