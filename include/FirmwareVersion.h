#pragma once

// ───────────────────────────────────────────────────────────────────────────
//  FirmwareVersion — the single source of truth for the version reported to
//  GoWater and used as the OTA image name on the server.
//
//  Bump it for every release (SemVer: MAJOR.MINOR.PATCH[.BUILD], all numeric so
//  GoWater's firmware.Compare orders it correctly).  It can also be injected at
//  build time, which keeps CI/tag-derived versions working:
//
//      build_flags = -DFIRMWARE_VERSION='"1.3.0"'
// ───────────────────────────────────────────────────────────────────────────

#ifndef FIRMWARE_VERSION
#define FIRMWARE_VERSION "0.1.1"
#endif
