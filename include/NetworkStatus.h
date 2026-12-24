#pragma once

#include <cstdint>

// ───────────────────────────────────────────────────────────────────────────
//  NetworkStatus — the *live* WiFi link state.
//
//  Kept separate from NetworkConfig on purpose: NetworkConfig holds what is
//  *stored* (NVS), this holds what is happening *right now*.  No heavy includes
//  (no WiFi.h), so the console can carry it without pulling in the whole stack.
// ───────────────────────────────────────────────────────────────────────────

struct NetworkStatus {
    const char* state;    // disabled | idle | connecting | connected | no-ssid | failed
    const char* address;  // dotted quad, "0.0.0.0" while not connected
    const char* host;     // mDNS name, e.g. "watertank.local"
    int32_t     rssi;     // dBm, 0 while not connected
};
