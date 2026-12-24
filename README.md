# boiler_controller

ESP32-S3 firmware for a **domestic hot-water (DHW) tank controller**. It reads
two NTC thermistors (top and bottom of the tank), drives a boiler through an SPI
digital potentiometer, switches a heat-pump relay, and exposes everything over
**Modbus RTU (RS485)**. A small in-house **rule engine** runs several heating
strategies (minimum temperature, PV surplus, hot-water boost, legionella cycle,
etc.) on top of the sensor and actuator layers.

---

## 1. Overview

The controller is the brain of a hot-water system that combines:

- a **boiler** whose output temperature is set electronically via an
  **MCP41010 digital potentiometer** (it emulates the boiler's own NTC sensor),
- a **heat pump** enabled/disabled through a **relay**,
- **two temperature probes** (top and bottom of the tank),
- **three status LEDs per probe** (cold / medium / high),
- a **Modbus RTU slave** interface (ID `77`) so an external PLC / SCADA /
  home-automation system can read status and send commands.

All decision logic lives in *rules*. Each rule listens to sensor events and
emits commands such as "run the heat pump" or "set the boiler to 55 °C". Two
aggregator rules (`HeatPumpControlRule` and `BoilerControlRule`) merge all those
requests into the actual hardware actions, so individual rules never touch
hardware directly.

---

## 2. Hardware

| Item | Value |
| :--- | :--- |
| MCU | ESP32-S3 (WROOM-1 on `rymcu-esp32-s3-devkitc-1`) |
| CPU | 240 MHz, dual core |
| Flash | 16 MB, DIO mode, 80 MHz |
| Framework | Arduino (PlatformIO `espressif32`) |
| Console | UART0 @ 115200 baud (logging via `ArduinoLog`) |
| Modbus bus | UART2, RS485 half-duplex @ 9600 baud, 8N1 |
| Modbus slave ID | 77 |
| Boiler interface | MCP41010 SPI digital pot (emulates boiler NTC) + relay for heat pump |
| Sensors | 2× NTC 10 kΩ thermistor, β = 3950 |

### Pin mapping

| Function | GPIO | Notes |
| :--- | :--- | :--- |
| NTC tank **top** | 5 | Analog input (ADC) |
| NTC tank **bottom** | 4 | Analog input (ADC) |
| **Relay** (heat pump) | 38 | Output, open-drain |
| SPI **MOSI** (MCP41010) | 40 | Digital pot |
| SPI **SCK** (MCP41010) | 41 | Digital pot |
| SPI **CS** (MCP41010) | 42 | Digital pot (MISO unused → `-1`) |
| RS485 **TX** | 17 | UART2 |
| RS485 **RX** | 16 | UART2 |
| RS485 **DIR** (RTS) | 18 | Transmit-enable, driven by UART in RS485 half-duplex mode |
| LED top **cold** | 37 | Blue |
| LED top **medium** | 36 | Yellow |
| LED top **high** | 35 | Red |
| LED bottom **cold** | 12 | Blue |
| LED bottom **medium** | 13 | Yellow |
| LED bottom **high** | 14 | Red |

LED thresholds (`TemperatureDisplay.cpp`):

| Probe | Low→Medium | Medium→High |
| :--- | :--- | :--- |
| Top | 35 °C | 55 °C |
| Bottom | 25 °C | 35 °C |

---

## 3. Software architecture

```
                 +-------------------------------------------------+
                 |                  Application                    |
                 |  (wires everything together, owns all objects)  |
                 +-------------------------------------------------+
                     |            |                |
      +--------------+            |                +-----------------+
      |                           |                                  |
      v                           v                                  v
+-------------+         +------------------+               +------------------+
| Temperature |         |   RuleEngine     |  Commands     |  ModbusDriver    |
| Sensor::    |  temp   | (ICommand        |<--------------| (RS485 slave 77) |
| Sensors     |-------->|  Dispatcher)     |-------------->|  FreeRTOS task   |
| (FreeRTOS   | callback|                  |  dispatch      |  + data mutex    |
|  task,Core1)|         +------------------+               +------------------+
+-------------+            |        ^
      |                    |        | dispatchCommand()
      v                    v        |
+-------------+      +-------------------------------+      +------------------+
| Temperature |      |           Rules               |      | BoilerController |
| Display     |      | MinTemp, HighProductionYield, |      |  (MCP41010 SPI + |
| (3 LEDs)    |      | HotWaterBoost, Legionella,    |----->|   relay)         |
+-------------+      | LowTempBoost, HeatPumpControl,|      +------------------+
                     | BoilerControl                 |              ^
                     +-------------------------------+              |
                              HeatPumpControlRule / BoilerControlRule
                              are the only rules that touch hardware
```

### Components

| Component | Files | Responsibility |
| :--- | :--- | :--- |
| `Application` | `Application.h/.cpp` | Root object. Constructs and owns every subsystem, registers the rules, wires callbacks, runs the main loop. |
| `TemperatureSensor` | `TemperatureSensor.h/.cpp` | Reads an NTC via ADC, converts resistance → temperature with the Steinhart–Hart equation, applies an exponential (alpha) filter, and fires a callback when the value changes by more than `CHANGE_DELTA`. Inner `Sensors` class runs one FreeRTOS task pinned to core 1 that reads all probes every second. |
| `TemperatureDisplay` | `TemperatureDisplay.h/.cpp` | Drives 3 LEDs (cold/medium/high) for one probe and returns a `TempReading` enum (`High=3, Medium=2, Low=1, Error=5`). |
| `RuleEngine` | `RuleEngine.h/.cpp` | Command dispatcher + scheduler. Holds a FreeRTOS command queue, the list of `RuleSlot`s (each carrying its `RuleState`), per-rule timers, the enabled/running rule masks, and the aggregate state (heating progress, heat-pump request count, boiler setpoint/output). |
| `IRule` / `ICommandDispatcher` | `IRule.h`, `ICommandDispatcher.h` | Interfaces for rules and for the object that dispatches commands / timers. |
| `RuleSetup.h` | `RuleSetup.h` | `Command` struct, the `HostCommandID` / `InternalCommandID` command sets, `isHostCommand()`, and the `RuleState` / `StopReason` lifecycle enums. The shared vocabulary between rules. |
| `ParameterRegistry` | `ParameterRegistry.h/.cpp` | Stores compiled default config + NVS-persisted overrides, grouped by rule. Thread-safe (internal mutex); returns typed config snapshots (`getConfig<T>()`) to rules and backs the Modbus config holding registers. |
| `BoilerController` | `BoilerController.h/.cpp` | Sets the boiler output temperature on the MCP41010 (maps °C → NTC resistance → 0–255 pot steps) and toggles the heat-pump relay. Fires a status callback. |
| `ModbusDriver` | `ModbusDriver.h/.cpp` | RS485/Modbus RTU slave. Owns a FreeRTOS task reading UART events, keeps the input/holding registers up to date, decodes incoming commands, and dispatches them to the `RuleEngine`. A mutex (`_dataLock`) guards register access. |
| Rules | `*Rule.h/.cpp` in `src/` and `include/` | Individual heating strategies (see §4). |

### Concurrency model

- **Arduino `setup()`/`loop()`** run on core 1 (`ARDUINO_RUNNING_CORE=1`).
- **`ModbusTask`** (`ModbusDriver`) — FreeRTOS task, priority 10, reads UART events and dispatches commands.
- **`TempReading`** (`TemperatureSensor::Sensors`) — FreeRTOS task pinned to core 1, priority 1, samples both probes every 1000 ms.
- **`RuleEngine::processCommands()`** is called from `loop()`; it (a) checks rule timers and (b) dequeues exactly one command per pass (`xQueueReceive` with a 1 s timeout).
- Cross-thread access to Modbus registers is serialised with `_dataLock` (`xSemaphoreCreateMutex`).
- Logging uses the `ArduinoLog` library on `Serial` (UART0) at a **configurable** level — register `334`, default `5` (TRACE).

### Data flow (a typical heating request)

1. `TempReading` task samples the top NTC → `TemperatureSensor` filters it → callback `Application::handleTopTemp`.
2. `Application` updates the display LEDs, writes the packed value to Modbus input register 0, and dispatches `CMD_NOTIFY_TEMP_TOP` (temp × 100) into the rule queue.
3. On the next `loop()`, `RuleEngine` delivers the command to every active rule.
4. A rule (e.g. `MinTemperatureRule`) decides the tank is too cold and dispatches `CMD_RELAY_CTRL_ON`.
5. `HeatPumpControlRule` receives that, adds a request, and calls `BoilerController::toggleHeatPump(true)`.
6. `BoilerController` fires its status callback → `Application::handleBoilerStatusChange` → `ModbusDriver` updates the relay register (2); `BoilerControlRule` separately reports the setpoint + emulated output to register 3.

---

## 4. Rule engine and rules

### How the engine works

- Each rule implements `IRule` and has a **bitmask ID** (`getId()`), i.e. `1 << bit`. Bits `0…15`
  are reserved for rules, bits `16…31` for system / pseudo-rule config (see *Configuration
  reference* in [communication_interface.md](communication_interface.md)):

  | Bit | Mask | Owner |
  | :--- | :--- | :--- |
  | 0 | `0x0001` | `MinTemperatureRule` |
  | 1 | `0x0002` | `HighProductionYieldRule` |
  | 2 | `0x0004` | `HotWaterBoostRule` |
  | 3 | `0x0008` | `LegionellaRule` |
  | 4 | `0x0010` | `LowTemperatureBoostRule` |
  | 5 | `0x0020` | `HeatPumpControlRule` |
  | 6 | `0x0040` | `BoilerControlRule` |
  | 7…15 | | reserved for future rules |
  | 16 | `0x00010000` | System / pseudo-rule: Display thresholds + sensor calibration offsets |

- Rules are registered in `Application`'s constructor with a default on/off flag.
- Every rule can implement these hooks:
  - `onInit(dispatcher)` — called when the rule is started; register timers and send initial requests here.
  - `processCommand(cmd, dispatcher)` — called for every command that is not handled by the engine itself.
  - `onTimer(dispatcher)` — called when the rule's registered timer expires.
  - `onStop(dispatcher)` — called when the rule stops; **must release all requests it made**.
- Rules communicate only through `dispatcher.dispatchCommand({id, data})` — never directly with hardware or other rules.
- A rule stops itself through `dispatcher.stopRule(*this, StopReason::Completed | StopReason::Tripped)`.
  The engine records *why*, and the rule stays **enabled** — only the rules mask disables it for good.
- Three independent facts are tracked per rule: **enabled** (policy, input register 7),
  **running** (state, register 6) and a per-rule **`RuleState`** at `8 + rule bit` — see *Rule state
  query* in [communication_interface.md](communication_interface.md).

### Rule inventory

| Rule | ID (bit) | Default | Class of action | Behaviour |
| :--- | :--- | :--- | :--- | :--- |
| `MinTemperatureRule` | `1` | **ON** | heat pump | Turns the heat pump on when the top temperature drops to ≤ 35 °C; turns it off again at ≥ 45 °C. |
| `HighProductionYieldRule` | `2` | **ON** | heat pump | Watches the energy balance. When PV surplus reaches ≤ −700 W (exporting) for 5 min, runs the heat pump until the tank reaches 58 °C, grid import exceeds 1000 W, or the watchdog (10 min without balance data) fires. Minimum run time 30 min. |
| `HotWaterBoostRule` | `4` | OFF | boiler | One-shot boost: requests the configured target (register `216`, default **65 °C**), then turns the boiler off and **completes** (`Completed`, latched — no automatic restart, not even after a reboot) when that target is reached. Re-trigger with `CMD_TRIGGER_RULE`. |
| `LegionellaRule` | `8` | OFF | boiler | Anti-legionella cycle: requests 75 °C, waits until the top reaches ≥ 70 °C, holds that for 15 min, then turns the boiler off and **completes** (`Completed`, latched — no automatic restart, not even after a reboot). Restarts warm-up if the temperature drops ≤ 65 °C during the hold. Re-trigger with `CMD_TRIGGER_RULE`. |
| `LowTemperatureBoostRule` | `16` | **ON** | boiler | Requests `targetTemp` (register `233`, default **36 °C**) when the top drops to ≤ `triggerTemp` (register `232`, default 30 °C); releases the request at ≥ `targetTemp`. |
| `HeatPumpControlRule` | `32` | **ON** | **hardware** | Aggregates all `CMD_RELAY_CTRL_ON/OFF` requests (keyed by requesting rule ID). Runs the relay while at least one request is active. Reports the request count. |
| `BoilerControlRule` | `64` | **ON** | **hardware** | Aggregates all `CMD_BOILER_*` temperature requests. While at least one request is active it emulates the boiler's NTC sensor the configured **heat offset** (register `250`, default **10 °C**) below the real top-probe reading, so the boiler always sees a deficit and keeps firing (the emulated value rises with the tank, throttling the boiler). With no active request the sensor is driven to idle (off). Also computes heating progress and applies safety timeouts (see below). |

### Safety behaviour in `BoilerControlRule`

- **Sensor timeout (15 min):** if no `CMD_NOTIFY_TEMP_TOP` arrives, the boiler is stopped to avoid overheating and the rule stops itself with `Tripped`.
- **Efficiency timeout (30 min):** if the measured top temperature has not risen by ≥ 1.5 °C within 30 min of starting a heating cycle, the boiler is stopped (assumed boiler fault) and the rule stops itself with `Tripped`.
- **Sensor error:** on `CMD_TOP_SENSOR_ERROR` / `CMD_BOTTOM_SENSOR_ERROR` the rule stops itself with `Tripped` (latched off, also across reboots) and the boiler is driven to idle (`90 °C` = off sentinel).
- All three are **latched** and visible as `Tripped`: re-run the rule with `CMD_TRIGGER_RULE` once the cause is fixed.
- Heating progress is reported as 0–100, or `0xFFFF` when a safety stop occurred.
- On **every** stop (cancel, `Completed`, `Tripped`) the rule publishes the idle snapshot — setpoint `90`, temperature given to the boiler `90`, progress `0` (`0xFFFF` after a safety stop) — so the status registers never keep values from a cycle that is already over.

### How the boiler output is driven (NTC emulation)

The MCP41010 replaces the boiler's own NTC sensor, so the value written to it is **the
temperature the boiler *thinks* it is producing** — *not* the requested setpoint. Feeding
the requested setpoint directly (e.g. 65 °C) would tell the boiler "you are already at
65 °C", so it would see no heat demand and never fire. The rule therefore works the
opposite way round:

- **Heat demand active** (`_activeRequests` non-empty): emulate `top-probe − heat offset`.
  The offset is a BoilerControl config parameter (register `250`, default **10 °C**); a second
  parameter (register `251`, default **0 °C**) trims the emulated value to cancel the MCP41010
  wiper / part tolerance. The
  boiler always believes its output is that much colder than the tank, so it keeps a deficit
  and fires. As the tank warms the emulated value rises and the boiler throttles — a natural,
  self-limiting closed loop.
- **No demand**: emulate idle (`90 °C` sentinel) → boiler off.

The demand is opened/closed by the requesting rules themselves (each releases its request
at its own target — e.g. `HotWaterBoostRule` at register `216`, `LowTempBoostRule` at
register `233`), so the tank stops heating at the requesting rule's target.

With several requests at once the rule keeps the whole collection but **aggregates to the
hottest demand**: every colder requester is satisfied on the way up, so the boiler heats until
the highest requested temperature is reached. That aggregated value is what input register **3**
reports as the setpoint (and what heating progress is measured against).

> Feeding a *lower* emulated value drives *more* heat: at 25 °C the pot is at step 0 (max
> firing), at 60 °C step 191, at 65 °C step 202, at 90 °C step 232 (off).
>
> The emulated curve is the boiler's own sensor table (manual §17.6), sampled every 5 °C, so the
> boiler sees the intended temperature to within one pot step (≈0.1 °C at 30 °C, ≈0.4 °C at 60 °C,
> ≈1.4 °C at 90 °C).



### Enabling / disabling rules remotely

**`CMD_SET_RULES_MASK` (ID `1`)** is the *policy*: it sets which rules are allowed to act. The engine
starts (`onInit`) newly enabled rules and stops (`onStop`) newly disabled ones. It deliberately does
**not** restart a rule that already stopped — that is what the trigger command is for.

**`CMD_TRIGGER_RULE` (ID `3`)** starts the rules in the bitmask *now* (enabling them if needed);
it is a no-op for a rule that is already running. This is the way to (re)run a one-shot rule
(`HotWaterBoostRule`, `LegionellaRule`) without juggling the mask.

**`CMD_CANCEL_RULE` (ID `4`)** stops the rules in the bitmask but leaves them enabled — handy to
abort a running cycle. They then sit in `Idle` and can be triggered again. **That state is
persisted**, so a cancelled rule stays stopped across a reboot instead of starting again on its own.

The two aggregator rules use bits `5` and `6` (`32`, `64`), so a typical mask keeps them set.
Disabling either of them is a **permanent hardware kill-switch** for that device (see
*communication_interface.md* §3.5) — worth knowing before you drop those bits by accident.

The policy mask is reported as the **enabled-rules mask** (input register 7); the **running-rules
mask** (input register 6) tracks what is executing right now. When a rule stops, only register 6
changes — register 7 keeps reflecting your intent.

**The policy is persisted.** Every change to the enabled set (via `CMD_SET_RULES_MASK` or
`CMD_TRIGGER_RULE`) is written to NVS (namespace `boiler_rules`, keys `enabled`, `completed`,
`tripped`, `stopped`; the namespace is versioned, see *NVS persistence and upgrades*) and reloaded at boot, so
an explicit disable — e.g. turning boiler control off — **survives a reboot**. Until the first mask
is ever sent, the boot policy is the compiled default (`0x0073`: MinTemperature,
HighProductionYield, LowTemperatureBoost, HeatPumpControl, BoilerControl); to return to it, send
that value as a normal mask.

**Stops are latched too.** When a rule stops itself (`Completed`, or `Tripped` on a safety fault) —
or when the operator stops it with `CMD_CANCEL_RULE` (`Idle`) — that fact is persisted as well. So a
one-shot rule that already ran (`LegionellaRule`, `HotWaterBoostRule`) **and** a rule that was
cancelled **do not start again after a reboot**. The enabled bit stays set, so the policy is
unchanged; just re-run the rule with `CMD_TRIGGER_RULE`.

---

## 5. Modbus interface

The device is a **Modbus RTU slave**, address **77**, on RS485 (UART2, 9600 8N1).

The complete register-level contract — input registers, rule-state interpretation, commands
(trigger / cancel / enable), every configuration parameter with its range and effect, and
ready-to-paste frames with pre-computed CRCs — lives in
**[communication_interface.md](communication_interface.md)**.

This README stays at the *behavioural* level (what each rule does and why); the file above is the
interface a PLC / SCADA programmer works from:

| Need | Document |
| :--- | :--- |
| Live state: temperatures, display status, boiler setpoint / temperature given to the boiler, heat-pump switch | `communication_interface.md` §1 |
| Rule state (enabled / running / latched) and how to interpret it | §2 |
| Triggering, cancelling, enabling and disabling rules | §3 |
| Configuration: all groups, defaults, ranges and what each value drives | §4 |
| Ready frames with CRCs, troubleshooting matrix | §5, §6 |

---

## 6. Building and flashing

This project uses **PlatformIO**.

```bash
# Build
pio run

# Upload to the board
pio run -t upload

# Open the serial monitor (115200 baud, with ESP32 exception decoder)
pio device monitor

# Clean
pio run -t clean
```

The environment is `freenove_esp32_s3_wroom` (defined in `platformio.ini`):

| Setting | Value |
| :--- | :--- |
| Platform | `espressif32` |
| Board | `rymcu-esp32-s3-devkitc-1` |
| Framework | `arduino` |
| Flash | 16 MB, DIO, 80 MHz |
| Upload speed | 460800 |
| Monitor speed | 115200 |
| Build type | `debug` |

### Dependencies (`lib_deps`)

| Library | Version | Purpose |
| :--- | :--- | :--- |
| `epsilonrt/Modbus-Serial` | `^2.0.5` | Modbus RTU slave implementation |
| `thijse/ArduinoLog` | `^1.1.1` | Lightweight logging over `Serial` |

### NVS persistence and upgrades

Both persisted namespaces carry a **layout revision**, and this firmware never reinterprets data
written by a different layout — there is no migration path:

| Namespace | Revision key | Current | Holds |
| :--- | :--- | :--- | :--- |
| `boiler_rules` | `ver` | `2` | enabled / completed / tripped / stopped rule masks |
| `boiler_cfg` | `cfgver` | `4` | one key per config register (`v<address>`) |

At boot the stored revision is compared with `NVS_LAYOUT_VERSION`. If they differ the whole
namespace is **erased** and rebuilt from the compiled defaults. Config keys are derived from the
register addresses (`v200`, `v248`, …), so renumbering the register map invalidates them by itself.

This revision is **not backward compatible** with earlier firmware — the rule IDs, the config
register addresses and the width of the override mask all changed. Two ways to move a board over:

```bash
# In place: the version guard wipes the stale namespaces on the first boot
pio run -t upload --upload-port COM4

# From scratch: erase the whole flash (config + calibration + firmware), then re-flash
pio run -t erase  --upload-port COM4
pio run -t upload --upload-port COM4
```

> `pio run -t erase` leaves the board **empty** — always follow it with an upload. If `erase` cannot
> sync (`No serial data received` / `Write timeout`), hold **BOOT**, tap **RESET**, release **BOOT**
> and retry — an under-powered USB port produces exactly the same symptom.

---

## 7. Repository layout

```
esp32_test02/
├── platformio.ini        # PlatformIO build configuration
├── context.md            # Older hand-written project notes (superseded by this README)
├── README.md             # Behaviour-level documentation (this file)
├── communication_interface.md  # Register-level Modbus contract: registers, commands, config, frames
├── src/                  # Implementation (.cpp)
│   ├── main.cpp          # Arduino setup()/loop()
│   ├── Application.cpp   # Top-level wiring and callbacks
│   ├── *Rule.cpp         # Rule implementations
│   ├── BoilerController.cpp
│   ├── ModbusDriver.cpp
│   ├── TemperatureSensor.cpp
│   ├── TemperatureDisplay.cpp
│   └── Utils.cpp
├── include/              # Headers (.h) mirroring src/
├── lib/                  # (empty) project-local libraries
├── test/                 # (empty) unit tests
└── tools/                # Python RS485 / Modbus RTU CLI (see tools/README.md)
```

---

## 8. License

This project is released under the **GNU General Public License v3.0**. See
[`LICENSE`](LICENSE) for the full text.

---

## 9. Notes for contributors and AI agents

This section is written to make it fast to build an accurate mental model of the
codebase and to make safe changes.

### File inventory

| File | Purpose |
| :--- | :--- |
| `src/main.cpp` | Arduino entry point; starts serial + `ArduinoLog`, constructs `Application`, forwards `loop()` to `app.processLoop()`. |
| `include/Application.h`, `src/Application.cpp` | Owns `RuleEngine`, `ModbusDriver`, `BoilerController`, two `TemperatureDisplay`s and the `TemperatureSensor::Sensors`. Registers the 7 rules. Defines `SLAVE_ID = 77`. Bridges sensor callbacks to Modbus + rule commands. |
| `include/IRule.h` | Abstract rule interface: `getId`, `onInit`, `onStop`, `processCommand`, `onTimer`, `getName`. |
| `include/ICommandDispatcher.h` | Interface the engine implements: `dispatchCommand`, `registerTimer`, `stopRule`. |
| `include/RuleSetup.h` | `Command` struct + the `HostCommandID` / `InternalCommandID` enums + `isHostCommand()` + the `RuleState` / `StopReason` enums. **Single source of truth for command IDs and their audience.** |
| `include/ParameterRegistry.h`, `src/ParameterRegistry.cpp` | Config store: compiled defaults + NVS overrides, grouped by rule; thread-safe typed accessors; backs the Modbus config registers (200+) and override mask. |
| `include/RuleEngine.h`, `src/RuleEngine.cpp` | Command queue, rule slots, timers, mask management, aggregate state. |
| `include/MinTemperatureRule.h`, `src/MinTemperatureRule.cpp` | Heat-pump min-temperature rule. |
| `include/HighProductionYieldRule.h`, `src/HighProductionYieldRule.cpp` | PV-surplus heat-pump rule. |
| `include/HotWaterBoostRule.h`, `src/HotWaterBoostRule.cpp` | One-shot boost to the configured target (register 216). |
| `include/LegionellaRule.h`, `src/LegionlleaRule.cpp` | Anti-legionella cycle (note the `.cpp` filename typo: `LegionlleaRule.cpp`). |
| `include/LowTemperatureBoostRule.h`, `src/LowTemperatureBoostRule.cpp` | Boiler low-temperature boost. |
| `include/HeatPumpControlRule.h`, `src/HeatPumpControlRule.cpp` | Aggregates heat-pump relay requests. |
| `include/BoilerControlRule.h`, `src/BoilerControlRule.cpp` | Aggregates boiler temperature requests; drives the boiler by emulating its NTC sensor the configured heat offset (default 10 °C) below the top-probe reading (MCP41010); safety timeouts. |
| `include/BoilerController.h`, `src/BoilerController.cpp` | MCP41010 SPI digital pot + relay; °C→resistance→pot-step mapping. |
| `include/ModbusDriver.h`, `src/ModbusDriver.cpp` | Modbus RTU slave, register map, UART task, command decode. |
| `include/TemperatureSensor.h`, `src/TemperatureSensor.cpp` | NTC sampling task + Steinhart–Hart + alpha filter. |
| `include/TemperatureDisplay.h`, `src/TemperatureDisplay.cpp` | 3-LED status display per probe. |
| `include/Utils.h`, `src/Utils.cpp` | `utils::calculateProgress(current, target, start)`. |

### Design patterns used

- **Command pattern** — everything is a `Command { id, data }` pushed through a
  queue; rules and hardware never call each other directly.
- **Observer / callbacks** — `std::function` callbacks connect sensors →
  `Application` and `BoilerController` → `Application`.
- **Strategy** — each rule is an interchangeable `IRule` implementation.
- **Aggregator** — `HeatPumpControlRule` and `BoilerControlRule` merge many
  rule requests into one hardware action.
- **RAII / rule-of-five** — classes are `final`, non-copyable, mostly non-movable,
  use `std::unique_ptr`/`std::vector`, and are marked `noexcept` where possible.


### Coding conventions

- Headers use `#pragma once`; classes are marked `final`.
- Copy and move constructors/assignment are explicitly `= delete` (or `default`
  for `TemperatureDisplay`) to prevent accidental copies.
- Constants live as `static constexpr` members (pin numbers, timeouts,
  thresholds) — no magic numbers in logic.
- Logging prefixes identify the source: `[APP]`, `[TEMP]`, `[MODBUS]`,
  `[RULE_ENGINE]`, `[BOILER_CTRL]`, `[BOILER_CTRL_RULE]`, `[MIN_TEMP_RULE]`, etc.
- Temperatures are carried internally as `float` (°C) and scaled by **×100** when
  sent through the command queue as `int32_t`.

**Logging policy.** The level is a config register (`334`, see
[communication_interface.md](communication_interface.md)) — pick it by intent:

| Level | Reserve it for |
| :--- | :--- |
| `E` | failures that need attention: sensor faults, watchdog trips, NVS/registry failures |
| `W` | rejected input: out-of-range writes, full queue, invalid readings |
| `I`/`N` | **events**: rule enable/disable/stop, target reached, restored state or config |
| `T` | per-**call** detail: what a rule received, what value went to the boiler |
| `V` | firehose: per sample / per timer tick, internal reports, repeat echoes |

Two rules keep this useful and cheap:

* **Never log inside a polled path.** `TemperatureSensor::checkReading()` asks for its calibration
  once a second and per probe — that `getConfig()` has no log for exactly this reason.
* **Never log per Modbus transaction.** `ParameterRegistry::readRegister()` is called once per
  descriptor, *twice per frame*, from the task that has to answer the master; logging there floods
  UART0 and delays the reply. The effective configuration is dumped once at boot
  (`ParameterRegistry::logEffectiveConfig()`) instead.

Because ArduinoLog gates the level *before* formatting the message and all our arguments are cheap
variables, call sites need no `if (Log.getLevel() >= …)` guards — a lower level already skips both
the formatting and the UART traffic.

### How to extend

**Add a new rule**

1. Create `include/MyRule.h` and `src/MyRule.cpp` implementing `IRule`.
2. Give it an unused ID bit in `getId()` (bits 0–4 and 14–15 are taken; use e.g. `32`, `64`, …).
3. In `onInit` call `dispatcher.registerTimer(*this, intervalMs, recurring)` if the
   rule needs periodic work.
4. Emit requests with `dispatcher.dispatchCommand({CMD_..., getId()})` and always
   release them in `onStop`.
5. Register it in `Application::Application()` via
   `_ruleEngine.registerRule(std::unique_ptr<MyRule>(new MyRule()), /*active=*/false);`.
6. Add any new command IDs to `RuleSetup.h` (keep them unique and grouped by range).

**Add a new Modbus register**

1. Add a `#define`/constant in `src/ModbusDriver.cpp` and register it in
   `initializeTaskLoop()` (`addIreg`/`addHreg`).
2. Update it through the mutex-protected helpers (`onNewTankTopTemperature`,
   etc.) or add a new `onXxx` method.
3. Document it in `communication_interface.md` (§1, register map).

**Add a new configurable parameter**

1. Add a `ParameterDescriptor` entry to the table in `src/ParameterRegistry.cpp`
   (`address = 200 + bitpos*8 + offset`, plus default/min/max/name). **Append it at the very
   end of the array** — the row order is load-bearing: the `getConfig<T>()` accessors and
   `validatePairs()` address rows by index, so inserting in the middle silently shifts them
   (and a missing row leaves a zero-filled phantom descriptor at address 0).
2. Extend the matching struct in `ParameterRegistry.h` and its `getConfig<T>()`
   specialisation (in `ParameterRegistry.cpp`), then read it in the consumer.
3. If the value belongs to a lower/upper pair, add it to `validatePairs()`.
4. Document it in the config-register table in `communication_interface.md` (§4).
5. If you *narrow* an existing range, bump `NVS_LAYOUT_VERSION` in `ParameterRegistry.h`, so a
   stale override cannot come back holding a value the new range would reject.

### Known quirks / gotchas

- The legionella implementation file is spelled `LegionlleaRule.cpp` (typo) while
  the header is `LegionellaRule.h` — the build relies on this exact name.
- `context.md` is an older set of notes; where it disagrees with this README, the code or
  `communication_interface.md` (e.g. holding-register addresses), **the code and the two markdown
  documents win**.
- `BoilerControlRule` uses `CMD_BOILER_OFF` (value `90`) as its "idle / off"
  sentinel temperature.
- The Modbus command registers are cleared by the firmware immediately after a
  command is consumed.
- `Application::processLoop()` triggers an immediate sensor re-read
  (`requireSensorUpdate()`) whenever the running-rules mask changes.
- Rules state is persisted in NVS (`boiler_rules`: `enabled`, `completed`, `tripped`, `stopped`) and
  restored at boot. Because the **whole** enabled mask is stored, a rule added by a later firmware
  update stays **disabled** until it is included in a mask (send one with its bit set).
- Persisted `completed`/`tripped`/`stopped` latch a rule off, so a one-shot that already ran — or a
  rule the operator cancelled with `CMD_CANCEL_RULE` — does not restart on boot (see *Rule state
  query* in [communication_interface.md](communication_interface.md)).
- `stopped` was added without bumping `ver`: like the other two masks it is derived from the rule
  states, and a missing key simply means "nothing was cancelled before the update".
- Every stop (cancel / `Completed` / `Tripped`) makes `BoilerControlRule` publish the idle snapshot
  (setpoint `90`, given temperature `90`, progress `0`, or `0xFFFF` for a safety stop), so input
  registers 3 and 4 can never keep values from a cycle that is already over — and the engine already
  holds the same idle sentinel at start-up, so register 3 reads `0x5A5A` (90/90) from the very first
  reply. Its boiler safety
  timeouts (registers `248`/`249`) call `dispatcher.stopRule(..., Tripped)`, so the fault is visible
  in the rule state instead of only in the log.
- **Boot / re-trigger transient (fixed):** `BoilerControlRule` now emulates `top-probe − heat offset`
  only once the first top-probe notification has arrived (`_hasSensorData`). Until then the emulated
  sensor is held at the 90 °C idle sentinel, so a demand that already exists at boot no longer makes
  the boiler fire at maximum for the first seconds (that used to be `0 °C − heat offset` → pot step 0,
  visible as `Set output temperature: -10.00 °C (mapped to 0)`). Hardware log after the fix:
  `Set output temperature: 90.00 °C (mapped to 232)` … then `Set output temperature: 12.29 °C
  (mapped to 0)` once the first reading (`22.29 °C`) arrived.
- A probe fault is **debounced**: `TemperatureSensor` requires **5 consecutive invalid samples**
  (≈5 s at the 1 Hz sampling rate) before it reports `NAN`. A single ADC glitch therefore neither
  flips the Modbus status to `Error` nor latches the aggregators as `Tripped` any more — while the
  fault persists an error is still reported (once per 5 samples) and the status register stays at
  `Error`. Field check: unplug the probe for <5 s → nothing happens; keep it unplugged >5 s →
  `[TEMP] SENSOR RANGE EXCEEDED` + `Tripped` in register 14.
- Rule IDs in use (all `1 << bit`, bits 0…6): `1` (MinTemperature), `2`
  (HighProductionYield), `4` (HotWaterBoost), `8` (Legionella), `16`
  (LowTemperatureBoost), `32` (HeatPumpControl), `64` (BoilerControl).
- The config-override mask is 32-bit: input register 24 carries the rule half (bits 0…15) and
  input register 27 the system half (bits 16…31).


