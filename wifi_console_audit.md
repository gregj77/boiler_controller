# WiFi / native-console stack — audit

Scope: the `status_over_wifi` branch of the boiler / heat-pump controller — the WiFi
link, the native serial console, the transport-mode switch, the comms watchdog and the
Modbus-TCP server. Reviewed against the behaviour-level docs (`README.md` §5) and the
register contract (`communication_interface.md` §4.10, §7).

Method: source review of every new translation unit plus a full PlatformIO build of the
`freenove_esp32_s3_wroom` environment.

> This file is a review artefact, not part of the shipped documentation set. The
> authoritative description of the features lives in `README.md` and
> `communication_interface.md`; this document only records **what was verified, what is
> missing and what could bite**.
>
> **Post-merge note (commit `8dc08f5`).** This branch has been merged into `main`. Gap 12
> and risk F are therefore resolved in the merged build: it carries both the WiFi/console
> stack *and* the `main` pot/sensor hardening (MCP periodic refresh, register 251, safe pot
> defaults). All other findings — in particular risk A, the comms-watchdog heartbeat
> policy — still apply.

## 1. Build verification

| Check | Result |
| :--- | :--- |
| `pio run -e freenove_esp32_s3_wroom` | **SUCCESS** (14 s incremental) |
| RAM | 48 680 B = **14.9 %** of 327 680 B |
| Flash | 827 149 B = **24.7 %** of 3 342 336 B |
| New dependencies pulled by the LDF | `WiFi`, `ESPmDNS`, `Preferences`, `SPI` (all in-tree, core-provided) |
| `lib_deps` change needed | **none** — WiFi / mDNS ship with the Arduino-ESP32 core |

The stack compiles clean on the pinned `espressif32 @ 6.12.0` platform. No warnings
observed for the new units.

## 2. Component map

| Unit | Role |
| :--- | :--- |
| `NetworkConfig` | SSID / passphrase / enabled flag, NVS namespace `net_cfg`. Deliberately **not** `ParameterRegistry` (strings do not fit a 16-bit min/max model). |
| `NetworkManager` | WiFi **STA** + mDNS `watertank.local`. Poll-driven (1 Hz), re-issues `WiFi.begin()` when the link is down. Live state via `NetworkStatus`. |
| `NetworkStatus` | Plain struct (no `WiFi.h`), so the console can print it without pulling the stack in. |
| `NativeConsole` | Line-based ASCII console: `PING/HELP/INFO/MODE/WIFI/NET/WATCHDOG/REBOOT`. Case-insensitive command word; arguments verbatim. |
| `TransportMode` / `SerialProtocol` | `Modbus (0) ↔ Serial (1)` and the `ISerialProtocol` strategy interface. |
| `SerialTransport` | RAII owner of UART2: pins, 9600 8N1, RS485 half-duplex, UART driver + event queue. |
| `SerialProtocolManager` | Owns the task, the protocol strategies, the switching policy and the NVS persistence of the mode (`transport`/`mode`). Polls the USB console in every mode (escape hatch). |
| `ConsoleProtocol` | `NativeConsole` as a strategy; only records a `MODE …` switch request. |
| `ModbusDriver` | RTU slave 77 as a strategy; reports register-300 writes via `pendingSwitch()`. |
| `CommsWatchdog` | Restart when no Modbus **TCP** master has read the device for N minutes. NVS `comms_wd`. |
| `ModbusTcpServer` | Modbus TCP on port 502, serving the **same** `RegisterImage`. Own task on core 0. FC 03/04/06/16 + exceptions. |
| `RegisterImage` / `RegisterMap` | The shared, mutex-guarded read model both transports serve. |
| `DebugRule` | Manual bring-up override (`CMD_DEBUG_OVERRIDE`, ID 5): raw pot step + relay, all other rules disabled. |

## 3. Threading model

| Task | Core / prio | Touches |
| :--- | :--- | :--- |
| `loop()` (Arduino) | core 1 | rule engine, `RegisterImage::refreshDerived`, `NetworkManager::loop`, `CommsWatchdog::loop`, log level |
| `SerialTask` (`SerialProtocolManager`) | prio 10 | UART2 protocol, **USB console**, NVS via `WIFI SET`, transport switch |
| `TempReading` (`Sensors`) | core 1, prio 1 | ADC → callbacks → `RegisterImage` telemetry |
| `ModbusTcpTask` | core 0, prio 5 | TCP serve loop, `RegisterImage` reads, `ParameterRegistry` writes, `CommsWatchdog::heartbeat` |

Shared state is guarded: `RegisterImage` and `ParameterRegistry` have their own mutexes
(`_lock`, 50 ms grace); NVS (Preferences) is internally serialised by ESP-IDF. The
`CommsWatchdog` fields are read/written without a lock, but they are word-sized and the
race is benign (worst case: one heartbeat or one restart decision is off by a tick).

## 4. What is verified — evidence

* **It builds and links** (§1) — the strongest automated check available without hardware.
* **The protocol is documented and matched against the code**: every reply string in
  `NativeConsole.cpp` has a row in `communication_interface.md` §7 (PING→PONG, `MODE=…`,
  `WIFI ssid=… passphrase=set|empty enabled=… state=… ip=… rssi=…`, `NET state=… ip=…
  rssi=… host=…`, `WATCHDOG mode=… timeout=…min armed=… silent=…min`). One drift, see §5.
* **Hardware-verified by the branch author** (recorded in `README.md`):
  * Modbus TCP probe (2026-12-19) returned real sensor data matching the RTU path.
  * Comms watchdog (2026-12-21): `once` costs exactly one reboot; `repeat` restarts on
    schedule with no boot loop; the `enabled` → `once` NVS migration works.
  * Transport switch + console over USB and RS485 (worked session in §7.1).
* **The switch cannot brick the board**: UART0 always speaks the console, so
  `MODE MODBUS` recovers a device left in `serial` mode (§4.10, escape hatch).
* **Single register image**: `ModbusTcpServer` reads through `RegisterImage` /
  `ParameterRegistry`, so there is no second bank to keep in sync (a real design win).

## 5. Gaps

1. **No HTTP / REST / web UI.** The WiFi link gives reachability only (ping + mDNS).
   `README` calls the REST API "the next step". Despite the branch name, there is **no
   status endpoint over WiFi yet** — the only WiFi service is Modbus TCP on 502.
2. **No OTA.** Neither `ArduinoOTA` nor an HTTP update path exists; reflashing needs USB.
3. **No hang watchdog.** `CommsWatchdog` restarts on *master silence*, not on a wedged
   task. A locked-up task that still holds the bus is not caught (`esp_task_wdt` absent;
   the README states this explicitly).
4. **No AP fallback / captive portal.** A typo in the passphrase leaves the device offline
   until the USB console re-provisions it. Acceptable by design, but worth stating.
5. **2.4 GHz only** — inherent to the ESP32-S3 radio; the SSID must exist on 2.4 GHz.
6. **The comms watchdog is blind to the RTU path.** Only a served **Modbus TCP** request
   counts as a heartbeat. Enabling `WATCHDOG` while the master polls over **RS485 (the
   default transport)** therefore reboots the device every timeout even though a master is
   reading it (§6-A).
7. **RTU vs TCP disagree on unmapped holding reads.** The RTU bank (`ModbusSerial`) is
   sparse, so reading an address that holds no parameter returns exception `0x02`; the TCP
   server returns `0` (`RegisterImage::readHolding` → `ParameterRegistry::readRegister`,
   which yields `0` for a non-descriptor). Same for out-of-range input reads (`readInput`
   returns `0`, no exception).
8. **TCP server is single-client and does not filter by unit id** — one master at a time;
   any unit id in the MBAP header is echoed and served.
9. **`tools/` ships PowerShell only** (`wifi_console.ps1`, `modbustcp_probe.ps1`,
   `enter_download_mode.ps1`) — no Python client for the console protocol.
10. **No automated tests** for the stack (`test/` is empty); the WiFi/console code is only
    exercised on hardware.
11. **Minor doc drift**: `communication_interface.md` §7.1 shows
    `INFO device=boiler_controller mode=modbus wifi=enabled ssid=MyNet`, but the code
    (`NativeConsole::handleInfo`) prints `INFO device=boiler_controller mode=… ssid=… net=…
    ip=…` — `wifi=` never appears, and `ssid=`/`net=` do. Cosmetic.
12. **Lacks the `main`-branch sensors/pot hardening.** This branch does **not** contain the
    `MCP_REFRESH_INTERVAL_MS` periodic re-write of the MCP41010 wiper, nor the `tempCalibrationC`
    register (251), that landed on `main` as commit `3c8c236 "glitch fixes"`. `BoilerController`
    here still defaults `_currentTemp = 0.0f` / `_digitalOutputValue = 0` (the "max heat" step)
    instead of the 90 °C / step-232 idle sentinel.

## 6. Risks (ordered by impact on a real installation)

**A. Comms watchdog vs an RTU-only master → scheduled reboots (highest).**
The heartbeat is raised **only** in `ModbusTcpServer::buildRead` / `buildWriteSingle` /
`buildWriteMultiple`. The RTU path never calls `heartbeat()`. On a typical install the
master polls over **RS485 in `modbus` mode** — so enabling `WATCHDOG <min>` arms a timer
that nothing can reset, and the device reboots every `<min>` even though the RS485 master
is reading it continuously. The watchdog is aimed at a TCP master that most deployments do
not have.
*Impact:* the boiler drops for ~2 s every timeout, forever.
*Fix options:* (a) count a **served RTU frame addressed to slave 77** as a heartbeat too
(the RTU path *can* distinguish its own frames — the meter traffic is other addresses),
or (b) only arm the watchdog when a TCP master has been seen recently, or (c) refuse to
enable it while the transport mode is `modbus`.

**B. `CMD_DEBUG_OVERRIDE` (ID 5) is a host command.**
`isHostCommand()` accepts ID 5, so a stray/erroneous Modbus write (over RTU **or TCP**,
i.e. reachable from the LAN) disables **every** other rule and drives the pot + relay
from config registers 256/257. With `BoilerControlRule` disabled, the boiler's own sensor
and efficiency **safety supervision is gone**. A one-register typo can leave the hardware
in a manual state.
*Fix:* make it console-only, require a magic `data` value, or at least log a loud warning
and auto-release after a timeout.

**C. Persisted `serial` transport mode on a shared RS485 bus.**
Register 300 is persisted, so a device left in `serial` comes back up speaking ASCII. On a
production trunk the Modbus master sees silence (or, as §6 of the interface doc warns, the
ASCII replies are merely noise the other slaves reject). Recovery is the USB console —
which needs physical access.
*Fix:* keep `modbus` on shared buses (the docs say so); consider refusing to persist
`serial` unless a console explicitly confirms it.

**D. No authentication, plaintext credentials.**
The console (USB + RS485) and Modbus TCP (502) grant full control: set WiFi credentials,
`REBOOT`, disable safety rules, drive hardware. The SSID/passphrase sit in NVS unencrypted.
*Fix:* trusted-LAN only; firewall port 502 to known masters. Acceptable for a home
installation, but it should be a conscious decision, not a surprise.

**E. TCP view lags by up to ~1 s after a write.**
`RegisterImage::refreshDerived()` runs in the main loop (1 Hz) and before every RTU frame —
**never** in the TCP reply path. A TCP master that writes a rule mask and immediately reads
back the masks/states can see the previous values until the next tick.

**F. Watchdog reboot interrupts the boiler emulation.**
A restart leaves the MCP41010 holding its last (volatile) setting until `setup()` re-writes
90 °C ~1–2 s later, so the boiler may see a stale demand across the reset. With this
branch's `_digitalOutputValue = 0` default, a glitch before the first write also means
"max heat". (The `main` branch fixed the default and added the periodic re-write — gap 12.)

**G. Not a hang watchdog.**
A wedged task that still holds the RS485/TCP ports is never restarted; only "the master
went quiet" is detected. `esp_task_wdt` is absent.

**H. RTU/TCP behavioural differences** (gap 7): a supervisor that talks to both transports
must expect `exception 0x02` from RTU and `0` from TCP for the same unmapped address.

## 7. Recommendations

1. **Settle the watchdog heartbeat policy (§6-A)** before enabling it anywhere real —
   this is the one item that can actively cause trouble on a standard RS485 install.
2. **Guard `CMD_DEBUG_OVERRIDE`** (§6-B): console-only or magic-value, plus a release
   timeout.
3. **Reconcile the branches.** Merge `main`'s `glitch fixes` (MCP refresh, register 251,
   safe `BoilerController` defaults, the Python Modbus tool) into `status_over_wifi`, or
   vice-versa, so a single build has both the WiFi stack and the pot/sensor hardening.
4. **Add the actual "status over WiFi"** — a minimal HTTP GET (JSON) of the input bank
   0…5 / rule block, then optionally a small HTML page. This is what the branch name
   implies and the README lists as the next step.
5. **Add OTA** (`ArduinoOTA` for bring-up, later an HTTP/HTTPS update) so reflashing does
   not require the USB cable.
6. **Add `esp_task_wdt`** to the critical tasks (rule engine, serial task, TCP task) for a
   genuine hang watchdog, complementary to `CommsWatchdog`.
7. **Make RTU and TCP read semantics consistent** (or document the difference in
   `communication_interface.md`).
8. **Ship a Python console client** in `tools/` alongside the PowerShell one (this is the
   original request that started this exercise).
9. **Add host-side unit tests** (or a native `test/` env) for `NativeConsole::feedLine`
   parsing and `RegisterImage` packing — currently the only test is on hardware.
10. **Fix the `INFO` doc drift** (gap 11) — either change the reply or the example.


