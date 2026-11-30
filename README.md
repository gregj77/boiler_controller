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
| `RuleEngine` | `RuleEngine.h/.cpp` | Command dispatcher + scheduler. Holds a FreeRTOS command queue, the list of `RuleSlot`s, per-rule timers, and the aggregate state (active-rule mask, heating progress, heat-pump request count). |
| `IRule` / `ICommandDispatcher` | `IRule.h`, `ICommandDispatcher.h` | Interfaces for rules and for the object that dispatches commands / timers. |
| `RuleSetup.h` | `RuleSetup.h` | `Command` struct, `CommandID` enum, and command-ID ranges. The shared vocabulary between rules. |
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
- Logging uses the `ArduinoLog` library at `LOG_LEVEL_VERBOSE` on `Serial`.

### Data flow (a typical heating request)

1. `TempReading` task samples the top NTC → `TemperatureSensor` filters it → callback `Application::handleTopTemp`.
2. `Application` updates the display LEDs, writes the packed value to Modbus input register 0, and dispatches `CMD_NOTIFY_TEMP_TOP` (temp × 100) into the rule queue.
3. On the next `loop()`, `RuleEngine` delivers the command to every active rule.
4. A rule (e.g. `MinTemperatureRule`) decides the tank is too cold and dispatches `CMD_RELAY_CTRL_ON`.
5. `HeatPumpControlRule` receives that, adds a request, and calls `BoilerController::toggleHeatPump(true)`.
6. `BoilerController` fires its status callback → `Application::handleBoilerStatusChange` → `ModbusDriver::onBoilerStatusChanged` updates input register 2.

---

## 4. Rule engine and rules

### How the engine works

- Each rule implements `IRule` and has a **bitmask ID** (`getId()`).
- Rules are registered in `Application`'s constructor with a default on/off flag.
- Every rule can implement these hooks:
  - `onInit(dispatcher)` — called when the rule is (re)activated; register timers and send initial requests here.
  - `processCommand(cmd, dispatcher)` — called for every command that is not handled by the engine itself.
  - `onTimer(dispatcher)` — called when the rule's registered timer expires.
  - `onStop(dispatcher)` — called when the rule is deactivated; **must release all requests it made**.
- Rules communicate only through `dispatcher.dispatchCommand({id, data})` — never directly with hardware or other rules.
- A rule's active state is mirrored in `_activeRulesMask` (Modbus input register 3) and the user's
  enable intent in `_enabledRulesMask` (Modbus input register 6) — see §5 for the difference.

### Rule inventory

| Rule | ID (bit) | Default | Class of action | Behaviour |
| :--- | :--- | :--- | :--- | :--- |
| `MinTemperatureRule` | `1` | **ON** | heat pump | Turns the heat pump on when the top temperature drops to ≤ 35 °C; turns it off again at ≥ 45 °C. |
| `HighProductionYieldRule` | `2` | **ON** | heat pump | Watches the energy balance. When PV surplus reaches ≤ −700 W (exporting) for 5 min, runs the heat pump until the tank reaches 58 °C, grid import exceeds 1000 W, or the watchdog (3 min without balance data) fires. Minimum run time 30 min. |
| `HotWaterBoostRule` | `4` | OFF | boiler | One-shot boost: requests 65 °C, then turns the boiler off and disables itself when 65 °C is reached. |
| `LegionellaRule` | `8` | OFF | boiler | Anti-legionella cycle: requests 75 °C, waits until the top reaches ≥ 70 °C, holds that for 15 min, then turns the boiler off and disables itself. Restarts warm-up if the temperature drops ≤ 65 °C during the hold. |
| `LowTemperatureBoostRule` | `16` | **ON** | boiler | Requests 35 °C when the top drops to ≤ 30 °C; cancels at ≥ 36 °C. |
| `HeatPumpControlRule` | `1<<14` | **ON** | **hardware** | Aggregates all `CMD_RELAY_CTRL_ON/OFF` requests (keyed by requesting rule ID). Runs the relay while at least one request is active. Reports the request count. |
| `BoilerControlRule` | `1<<15` | **ON** | **hardware** | Aggregates all `CMD_BOILER_*` temperature requests, picks the **highest** requested temperature, and ramps the boiler output toward it at 0.2 °C/s. Also computes heating progress and applies safety timeouts (see below). |

### Safety behaviour in `BoilerControlRule`

- **Sensor timeout (15 min):** if no `CMD_NOTIFY_TEMP_TOP` arrives, the boiler is stopped to avoid overheating.
- **Efficiency timeout (30 min):** if the measured top temperature has not risen by ≥ 1.5 °C within 30 min of starting a heating cycle, the boiler is stopped (assumed boiler fault).
- **Sensor error:** on `CMD_TOP_SENSOR_ERROR` / `CMD_BOTTOM_SENSOR_ERROR` the rule disables itself and the boiler is driven to idle (`90 °C` = off sentinel).
- Heating progress is reported as 0–100, or `0xFFFF` when a safety stop occurred.

### Enabling / disabling rules remotely

Send the `CMD_SET_RULES_MASK` command (ID `1`) with the desired bitmask as the command data. The engine then calls `onInit` on newly enabled rules and `onStop` on newly disabled ones. The two aggregator rules use the high bits (`1<<14`, `1<<15`), so a typical mask keeps them set.

The requested mask is stored as the **enabled-rules mask** (input register 6); the **active-rules mask** (input register 3) then tracks which of those are actually running. When a rule later self-terminates, only register 3 changes — register 6 keeps reflecting your intent.

---

## 5. Modbus interface

The device is a **Modbus RTU slave**, address **77**, on RS485 (UART2, 9600 8N1).

### Input registers (function code 04 — read)

| Address | Name | Description |
| :--- | :--- | :--- |
| 0 | `TOP_TANK_TEMP_REGISTER` | Top probe, packed: `(status × 10000) + (temp × 10)` |
| 1 | `BOTTOM_TANK_TEMP_REGISTER` | Bottom probe, packed: `(status × 10000) + (temp × 10)` |
| 2 | `BOILER_CONTROL_REGISTER` | Boiler, packed: `(relayOn × 10000) + (outputTemp × 10)` |
| 3 | `ACTIVE_RULES_MASK_REGISTER` | Rules **currently running** in the engine (drops when a rule self-terminates) |
| 4 | `BOILER_PROGRESS_REGISTER` | Heating progress 0–100, or `0xFFFF` on safety stop |
| 5 | `HEAT_PUMP_REQUESTS_REGISTER` | Number of active heat-pump requests |
| 6 | `ENABLED_RULES_MASK_REGISTER` | Rules the **user has enabled** (intent; survives self-termination) |
| 7 | `CONFIG_OVERRIDE_MASK_REGISTER` | Bitmask: bit N = 1 if the rule at bitpos N has ≥1 overridden parameter |
| 8 | `CONFIG_WRITE_STATUS_REGISTER` | Last config write result: `0x0000` = accepted, `0xFFFF` = rejected |

**`status` field** (LED/readout state): `3 = High`, `2 = Medium`, `1 = Low`, `5 = Error`.

**Decoding a temperature register:**

```
status = value / 10000
temp   = (value % 10000) / 10.0    // °C
```

Example: value `30456` (`0x76F8`) → status `3` (High), temperature `45.6 °C`.

### Enabled vs Active rules mask

Two separate registers expose rule state, and they mean different things:

| Register | Name | Answers the question | Changes when… |
| :--- | :--- | :--- | :--- |
| 6 | **Enabled** rules mask | *"Which rules did the user ask for?"* | A `CMD_SET_RULES_MASK` command is received, or at boot from the rules registered as active. |
| 3 | **Active** rules mask | *"Which rules is the engine actually running right now?"* | The above, **plus** when a rule terminates itself (safety trip, cycle complete) via `disableRule()`. |

- A rule can be **enabled but not active**: the user enabled it, but the rule has since self-terminated
  (e.g. `LegionellaRule` after finishing its cycle, `BoilerControlRule` after a safety timeout).
- A rule is **never active unless enabled**: the active set is always a subset of the enabled set.

**Example:** the user enables Legionella (bit `8`). While the cycle runs, both masks have bit `8` set.
When the cycle finishes and the rule disables itself:

```
Enabled mask (reg 6):  ... 1 ...   (bit 8 still set — the user still wants it)
Active  mask (reg 3):  ... 0 ...   (bit 8 cleared — it is no longer running)
```

Bits not covered by any registered rule are filtered out of both masks, so an unknown bit
sent in `CMD_SET_RULES_MASK` will not appear in the enabled mask.

### Configuration registers (function code 03 read / 06 write)

Runtime-tunable parameters live in a dedicated holding-register block managed by the
`ParameterRegistry` class. Addresses follow a fixed formula so they map cleanly onto rule IDs:

```
address = 200 + (bitpos * 8) + offset        bitpos = log2(ruleId)
```

Each parameter is a single 16-bit register (8-bit values use the low byte; the high byte is 0).
The **compiled default is the minimum allowed value** — writes below it are rejected.

| Register | Group (bitpos) | Parameter | Unit | Default | Range |
| :--- | :--- | :--- | :--- | :--- | :--- |
| 200 | MinTemp (0) | Trigger temp | °C | 35 | 35…99 |
| 201 | MinTemp (0) | Target temp | °C | 45 | 45…99 |
| 208 | HighProd (1) | Max tank temp | °C | 58 | 58…99 |
| 209 | HighProd (1) | Min run time | min | 30 | 30…255 |
| 210 | HighProd (1) | Confirmation time | min | 5 | 5…255 |
| 211 | HighProd (1) | Watchdog timeout | min | 3 | 3…255 |
| 212 | HighProd (1) | PV threshold | W | −700 | −10000…10000 |
| 213 | HighProd (1) | Import limit | W | 1000 | 0…10000 |
| 232 | LowTempBoost (4) | Trigger temp | °C | 30 | 20…99 |
| 233 | LowTempBoost (4) | Target temp | °C | 36 | 20…99 |
| 240 | System/Display (5) | Top cold→medium | °C | 35 | 35…99 |
| 241 | System/Display (5) | Top medium→high | °C | 55 | 55…99 |
| 242 | System/Display (5) | Bottom cold→medium | °C | 25 | 25…99 |
| 243 | System/Display (5) | Bottom medium→high | °C | 35 | 35…99 |
| 320 | BoilerControl (15) | Sensor timeout | min | 15 | 15…255 |
| 321 | BoilerControl (15) | Efficiency timeout | min | 30 | 30…255 |

#### Validation (ACK / NACK)

* **Range:** each value must be within its `[default, max]` range.
* **Cross-parameter:** for the paired temperature values the lower must be **strictly less** than
  the upper — MinTemp (`201 > 200`), LowTempBoost (`233 > 232`), Display top (`241 > 240`),
  Display bottom (`243 > 242`).
* A rejected write leaves the register at its previous value and sets input register **8** to `0xFFFF`.
* An accepted write sets input register **8** to `0x0000`.

#### Persistence

Accepted overrides are written to NVS flash (namespace `boiler_cfg`, one key per register) and
reloaded at boot, so they survive power cycles. `CONFIG_OVERRIDE_MASK` (input register 7) tells
you which rule groups currently hold an override. Send `CMD_CLEAR_CONFIG` to reset selected
groups back to their compiled defaults.

### Holding registers (function code 03/06/16)

| Address | Name | Description |
| :--- | :--- | :--- |
| 21 | `DEVICE_ID_REGISTER` | Constant `0` |
| 22 | `DEVICE_ID_REGISTER + 1` | Slave ID (77) — always kept in sync |
| 1000 | `CMD_TYPE_REG` | Command ID to execute (write here to send a command) |
| 1001 | `CMD_HIGH_REG` | High 16 bits of the command's 32-bit signed data |
| 1002 | `CMD_LOW_REG` | Low 16 bits of the command's 32-bit signed data |

### Sending a command

1. Write the command **ID** to register `1000`.
2. Write the 32-bit data **high word** to `1001` and **low word** to `1002`
   (for small values, high word = `0`, low word = value).
3. The `ModbusTask` picks it up on the next UART event, reassembles the command,
   clears all three registers back to `0`, and dispatches it to the `RuleEngine`.

> The registers are auto-cleared after processing, so write all three before the
> slave is polled, or expect to resend.

### Command ID reference (`RuleSetup.h`)

| ID | Name | Meaning | Send from a master? |
| :--- | :--- | :--- | :--- |
| 1 | `CMD_SET_RULES_MASK` | Set the active-rules bitmask (data = mask) | **yes** — enable/disable rules (Recipe 3) |
| 2 | `CMD_CLEAR_CONFIG` | Reset config overrides for the rules in the bitmask (data = rule bitmask; bit=1 → reset that rule to defaults) | **yes** |
| 10 | `CMD_RELAY_CTRL_ON` | Request heat-pump on (data = requesting rule ID) | **yes** — Recipe 4 |
| 11 | `CMD_RELAY_CTRL_OFF` | Request heat-pump off (data = requesting rule ID) | **yes** — Recipe 4 |
| 25 | `CMD_BOILER_25_DEGREES` | Request boiler 25 °C (data = requesting rule ID) | **yes** — Recipe 2 |
| 35 | `CMD_BOILER_35_DEGREES` | Request boiler 35 °C | **yes** — Recipe 2 |
| 45 | `CMD_BOILER_45_DEGREES` | Request boiler 45 °C | **yes** — Recipe 2 |
| 55 | `CMD_BOILER_55_DEGREES` | Request boiler 55 °C | **yes** — Recipe 2 |
| 65 | `CMD_BOILER_65_DEGREES` | Request boiler 65 °C | **yes** — Recipe 2 |
| 75 | `CMD_BOILER_75_DEGREES` | Request boiler 75 °C | **yes** — Recipe 2 |
| 90 | `CMD_BOILER_OFF` | Cancel the caller's boiler temperature request | **yes** — Recipe 2 |
| 100 | `CMD_NOTIFY_TEMP_TOP` | (internal) new top temperature, data = temp × 100 | **no** — spoofs sensor data |
| 101 | `CMD_NOTIFY_TEMP_BOTTOM` | (internal) new bottom temperature, data = temp × 100 | **no** — spoofs sensor data |
| 102 | `CMD_NOTIFY_ENERGY_BALANCE` | grid power balance in W (negative = export) | **yes** — Recipe 1 |
| 201 | `CMD_TOP_SENSOR_ERROR` | (internal) top sensor failure | **emergency only** — see note |
| 202 | `CMD_BOTTOM_SENSOR_ERROR` | (internal) bottom sensor failure | **emergency only** — see note |
| 300 | `CMD_BOILER_PROGRESS` | (internal) heating progress report | **no** — overwrites input reg 4 |
| 301 | `CMD_HEAT_PUMP_REQUESTS` | (internal) heat-pump request count report | **no** — overwrites input reg 5 |

To feed the PV/energy logic from an external meter, send `CMD_NOTIFY_ENERGY_BALANCE`
(ID `102`) with the signed 32-bit balance in watts via the command registers.

> **Only send the commands marked “yes” from a Modbus master.** The internal notifications
> (100, 101, 300, 301) inject fake sensor values into the rules or overwrite the firmware's own
> observability registers (4/5), and the sensor-error commands (201, 202) act as an **emergency
> stop**: `BoilerControlRule` and `HeatPumpControlRule` disable themselves, the boiler is driven
> to idle and the heat pump is switched off. Use 201/202 deliberately, as a remote trip.

### Protocol examples (Modbus RTU request / reply)

All examples use **slave ID 77 (`0x4D`)**, RTU framing, 9600 8N1. `CRCl CRCh` stands for the
two CRC bytes the master computes over the frame. Registers are raw 16-bit words (big-endian
on the wire).

| Operation | Function code | Used for |
| :--- | :--- | :--- |
| Read Input Registers | `04` | live state: temperatures, masks, status |
| Read Holding Registers | `03` | current config values, device id |
| Write Single Register | `06` | one config parameter |
| Write Multiple Registers | `16` (`0x10`) | the command block (1000–1002) or several config values |

#### Reading state

**Read everything in one call** — input registers 0–8 (9 registers):

```
Req:  4D 04 00 00 00 09 CRCl CRCh
Resp: 4D 04 12 <18 data bytes> CRCl CRCh
```

| Reg | Example bytes | Meaning |
| :--- | :--- | :--- |
| 0 | `76 F8` | Top temp: `0x76F8` = 30456 → status 3 (High), 45.6 °C |
| 1 | `27 F1` | Bottom temp: `0x27F1` = 10225 → status 1 (Low), 22.5 °C |
| 2 | `29 36` | Boiler: `0x2936` = 10550 → relay ON, output 55.0 °C |
| 3 | `C0 13` | Active rules mask |
| 4 | `00 2D` | Heating progress (45 %) |
| 5 | `00 01` | Heat-pump request count |
| 6 | `C0 13` | Enabled rules mask |
| 7 | `00 00` | Config override mask |
| 8 | `00 00` | Last write status (`0x0000` = OK) |

**Read the enabled rules mask** (input register 6):

```
Req:  4D 04 00 06 00 01 CRCl CRCh
Resp: 4D 04 02 C0 13 CRCl CRCh      → 0xC013 (boot default)
```

**Read the top temperature** (input register 0):

```
Req:  4D 04 00 00 00 01 CRCl CRCh
Resp: 4D 04 02 76 F8 CRCl CRCh      → 0x76F8 = 30456 → 45.6 °C, LED status High
```

**Read a config group** (holding registers, FC 03). Read MinTemp (200–201):

```
Req:  4D 03 00 C8 00 02 CRCl CRCh
Resp: 4D 03 04 00 23 00 2D CRCl CRCh   → reg 200 = 35 (trigger), reg 201 = 45 (target)
```

Read HighProd (208–213, 6 registers):

```
Req:  4D 03 00 D0 00 06 CRCl CRCh
Resp: 4D 03 0C <12 data bytes> CRCl CRCh
```

> The config registers are **not contiguous** — read each group separately:
> MinTemp `200` (2), HighProd `208` (6), LowTempBoost `232` (2), Display `240` (4),
> BoilerControl `320` (2). Addresses outside a group are not registered and must not be
> included in a read range (the slave returns an exception for unregistered addresses).

#### Writing a config parameter (single register, FC 06)

**Set MinTemp target to 55 °C** (holding register 201 = `0xC9`):

```
Req:  4D 06 00 C9 00 37 CRCl CRCh      (0x0037 = 55)
Resp: 4D 06 00 C9 00 37 CRCl CRCh      (echo)
```

**Set HighProd PV threshold to −750 W** (holding register 212 = `0xD4`, signed int16):

```
Req:  4D 06 00 D4 FD 12 CRCl CRCh      (0xFD12 = −750)
Resp: 4D 06 00 D4 FD 12 CRCl CRCh
```

**Verify** — read the write-status register (input register 8):

```
Req:  4D 04 00 08 00 01 CRCl CRCh
Resp: 4D 04 02 00 00 CRCl CRCh         → 0x0000 = accepted; 0xFFFF = rejected
```

Then read the value back (holding register 212):

```
Req:  4D 03 00 D4 00 01 CRCl CRCh
Resp: 4D 03 02 FD 12 CRCl CRCh         → −750
```

> **The FC 06 response only echoes the value** — it does *not* signal acceptance. The firmware
> validates *after* replying and reverts the register if the value is rejected, so always
> confirm with input register 8 (and/or a read-back).

#### Configuration workflow

A robust master applies config in a deterministic order:

| Step | Action | Frame (schematic) | Result register |
| :--- | :--- | :--- | :--- |
| 1 | Read override mask | `4D 04 00 07 00 01 …` | input reg 7 |
| 2 | Read current values | `4D 03 <addr> <count> …` | holding regs |
| 3 | If any override bits are set, reset those groups | cmd block: type = 2 | input reg 7 clears |
| 4 | Write the new values | `4D 06 <addr> <value> …` | holding regs |
| 5 | Verify | `4D 04 00 08 00 01 …` + read-back | input reg 8 = 0 |

**Step 3 in detail** — send `CMD_CLEAR_CONFIG` (ID 2) for the groups you are about to write.
Write registers 1000–1002 with FC 16 (byte count 6):

```
Req:  4D 10 03 E8 00 03 06 00 02 00 00 00 02 CRCl CRCh
                 ^1000 ^qty=3 ^bc=6 type=2  hi=0   lo=0x0002 (HighProd only)
```

Use `lo = 0xFFFF` to clear **all** overrides. The mask bits match the rule IDs
(bit 0 = MinTemp, bit 1 = HighProd, bit 4 = LowTempBoost, bit 5 = Display, bit 15 = BoilerControl).

#### Issuing commands

All commands use the same three-register block — write the command **ID** to register 1000, the
**high** word of the 32-bit data to 1001 and the **low** word to 1002, all in a single FC 16
frame (start `1000`, quantity `3`, byte count `6`).

> After the slave processes a command it clears registers 1000–1002 back to `0`, so a
> command is consumed exactly once. Reading register 1000 back and seeing `0x0000` confirms
> the command was picked up.

The three most common external commands are covered in **Command recipes** below.

**Factory-reset all config overrides** (`CMD_CLEAR_CONFIG`, ID 2):

```
Req:  4D 10 03 E8 00 03 06 00 02 00 00 FF FF CRCl CRCh
```

#### Command recipes

Every recipe below uses the same three-register block (FC 16, start `1000`, quantity `3`), so
only the three data words differ. The response to *every* command is the standard FC 16 echo:

```
Resp: 4D 10 03 E8 00 03 CRCl CRCh
```

i.e. `[slave] [0x10] [start=1000] [qty=3] [CRC]` — Modbus returns no command-specific result,
so confirm the effect by reading the relevant input register (given in each recipe).

##### Recipe 1 — Notify the power balance (`CMD_NOTIFY_ENERGY_BALANCE`, ID 102)

Feed the current grid power balance to `HighProductionYieldRule`. The data is a **signed
32-bit** integer in watts, and **the sign matters**:

| Sign | Meaning | Effect on `HighProductionYieldRule` |
| :--- | :--- | :--- |
| **negative** (≤ `pvThreshold`, default −700 W) | **exporting** (PV surplus) | may start the heat pump |
| **positive** (≥ `importLimit`, default 1000 W) | **importing** from the grid | stops / blocks the heat pump |

A negative value is transmitted in **two's complement**: split the 32-bit number into a high
word and a low word (both big-endian on the wire).

**Exporting 700 W** → `−700` = `0xFFFFFD44` → high `0xFFFF`, low `0xFD44`
(`CMD_NOTIFY_ENERGY_BALANCE` = 102 = `0x66`):

```
Req:  4D 10 03 E8 00 03 06 00 66 FF FF FD 44 CRCl CRCh
                       ^id=102  ^hi=0xFFFF  ^lo=0xFD44   (0xFFFFFD44 = −700 W)
Resp: 4D 10 03 E8 00 03 CRCl CRCh
```

**Importing 1500 W** → `+1500` = `0x000005DC` → high `0x0000`, low `0x05DC`:

```
Req:  4D 10 03 E8 00 03 06 00 66 00 00 05 DC CRCl CRCh
                       ^id=102  ^hi=0x0000  ^lo=0x05DC   (0x000005DC = +1500 W)
Resp: 4D 10 03 E8 00 03 CRCl CRCh
```

> Keep sending this at least every `watchdogTimeout` minutes (default 3). If the balance data
> stops arriving while the rule is running, the watchdog stops the heat pump. Thresholds are
> configurable: `pvThreshold` (holding reg 212), `importLimit` (213), `watchdogTimeout` (211).

**Verify:** there is no dedicated balance register. Read the active-rules mask (input reg 3);
bit `1` (`0x0002`) means `HighProductionYield` is running, i.e. the negative balance was accepted:

```
Req:  4D 04 00 03 00 01 CRCl CRCh
Resp: 4D 04 02 C0 13 CRCl CRCh      → 0xC013: bit 1 (0x0002) set = HighProductionYield active
```

##### Recipe 2 — Request a boiler temperature (`CMD_BOILER_*`)

The boiler's output temperature is **not continuous** — you can request only one of a fixed
set of setpoints. The temperature is encoded in the **command ID itself** (the ID *is* the
temperature) and the 32-bit **data** word carries a **requester ID** (an arbitrary key that
says *who* is asking). `BoilerControlRule` aggregates every request and drives the boiler to
the **highest** temperature asked for.

| Command ID | `CMD_` name | Effect |
| :--- | :--- | :--- |
| 25 | `CMD_BOILER_25_DEGREES` | request 25 °C |
| 35 | `CMD_BOILER_35_DEGREES` | request 35 °C |
| 45 | `CMD_BOILER_45_DEGREES` | request 45 °C |
| 55 | `CMD_BOILER_55_DEGREES` | request 55 °C |
| 65 | `CMD_BOILER_65_DEGREES` | request 65 °C |
| 75 | `CMD_BOILER_75_DEGREES` | request 75 °C |
| **90** | **`CMD_BOILER_OFF`** | **cancel the request with the same requester ID (boiler off)** |

There is no 30 / 40 / 50 / 60 / 70 °C — pick the nearest available setpoint. The value `90`
is the **off sentinel**: it does *not* mean "90 °C", it removes the request keyed by the same
requester ID (the internal rules also use `90` as their idle temperature).

The **requester ID** (data word) must be unique per concurrent requester. Built-in rules use
their own rule IDs (`1`, `2`, `4`, `8`, `16`, `1<<14`, `1<<15`); an external master should use
a value outside that set — the examples below use `100` (`0x64`).

**Request 55 °C** with requester ID `100` (`CMD_BOILER_55_DEGREES` = 55 = `0x37`, data = `100`
= `0x00000064` → high `0x0000`, low `0x0064`):

```
Req:  4D 10 03 E8 00 03 06 00 37 00 00 00 64 CRCl CRCh
                       ^id=55   ^hi=0x0000  ^lo=0x0064   (requester = 100)
Resp: 4D 10 03 E8 00 03 CRCl CRCh
```

**Cancel that request** (boiler off) with the **same** requester ID `100`
(`CMD_BOILER_OFF` = 90 = `0x5A`):

```
Req:  4D 10 03 E8 00 03 06 00 5A 00 00 00 64 CRCl CRCh
                       ^id=90   ^hi=0x0000  ^lo=0x0064   (requester = 100)
Resp: 4D 10 03 E8 00 03 CRCl CRCh
```

> If another requester is also asking for a temperature, the boiler keeps running at the
> highest request; cancelling only your own ID does not switch the boiler fully off.

**Verify:** read the boiler register (input reg 2) — packed `(relayOn × 10000) + (outputTemp × 10)`.
The output ramps toward the target at 0.2 °C/s:

```
Req:  4D 04 00 02 00 01 CRCl CRCh
Resp: 4D 04 02 29 36 CRCl CRCh      → 0x2936 = 10550 → relay ON, output 55.0 °C
```

##### Recipe 3 — Activate the Legionella rule (`CMD_SET_RULES_MASK`, ID 1)

`LegionellaRule` is registered **off by default**. Enable it by setting its bit in the rules
mask with `CMD_SET_RULES_MASK`. The Legionella rule ID is `8` (mask value `0x0008`, bit 3).

The mask is a bitmask of **all** rules you want enabled, so first read the current enabled mask
(input reg 6) and **OR** in the Legionella bit:

```
Req:  4D 04 00 06 00 01 CRCl CRCh
Resp: 4D 04 02 C0 13 CRCl CRCh      → current enabled mask = 0xC013 (boot default)
```

Boot default `0xC013` = MinTemp (`1`) + HighProd (`2`) + LowTempBoost (`16`) + HeatPumpControl
(`1<<14`) + BoilerControl (`1<<15`). OR-in Legionella (`8`):

```
0xC013 | 0x0008 = 0xC01B
```

Write the new mask as `CMD_SET_RULES_MASK` (ID 1 = `0x0001`, data = `0x0000C01B` → high
`0x0000`, low `0xC01B`):

```
Req:  4D 10 03 E8 00 03 06 00 01 00 00 C0 1B CRCl CRCh
                       ^id=1    ^hi=0x0000  ^lo=0xC01B   (rules mask)
Resp: 4D 10 03 E8 00 03 CRCl CRCh
```

The engine calls `onInit` on the newly enabled rule, which immediately requests the boiler at
75 °C for the anti-legionella warm-up.

**Verify** — while the cycle runs, both masks carry the Legionella bit (read input reg 3 and 6):

```
Req:  4D 04 00 03 00 02 CRCl CRCh
Resp: 4D 04 04 C0 1B C0 1B CRCl CRCh     → active 0xC01B, enabled 0xC01B: bit 3 (0x0008) set
```

> When the cycle completes, `LegionellaRule` disables **itself**: the **active** mask (reg 3)
> drops bit `0x0008` while the **enabled** mask (reg 6) keeps it, because the user still asked
> for it (see "Enabled vs Active rules mask").

**Deactivate** — send the mask again **without** the Legionella bit (`0xC013`):

```
Req:  4D 10 03 E8 00 03 06 00 01 00 00 C0 13 CRCl CRCh
Resp: 4D 10 03 E8 00 03 CRCl CRCh
```

> **Other optional rules use the same mechanism.** `HotWaterBoostRule` (rule ID `4`, mask value
> `0x0004`) is a one-shot boost: enable it and it requests 65 °C, then disables itself once the
> top probe reaches 65 °C. `MinTemperatureRule` (`1`), `HighProductionYieldRule` (`2`) and
> `LowTemperatureBoostRule` (`16`) are on by default; keep both aggregators (`1<<14` for the heat
> pump, `1<<15` for the boiler) set or hardware control stops working.

##### Recipe 4 — Directly control the heat pump (`CMD_RELAY_CTRL_ON` / `CMD_RELAY_CTRL_OFF`)

Besides letting the rules decide, a master can request the heat-pump relay directly, exactly
like a rule would. `HeatPumpControlRule` aggregates requests the same way `BoilerControlRule`
does: each request is keyed by a **requester ID** (the data word) and the relay runs while at
least one request is active. Use a requester ID outside the built-in rule IDs (`1`, `2`, `4`,
`8`, `16`, `1<<14`, `1<<15`) — the examples use `100` (`0x64`).

| Command ID | `CMD_` name | Effect |
| :--- | :--- | :--- |
| 10 | `CMD_RELAY_CTRL_ON` | add a heat-pump request for the given requester ID |
| 11 | `CMD_RELAY_CTRL_OFF` | remove the heat-pump request for the given requester ID |

**Turn the heat pump on** with requester ID `100` (`CMD_RELAY_CTRL_ON` = 10 = `0x0A`,
data = `100` = `0x00000064` → high `0x0000`, low `0x0064`):

```
Req:  4D 10 03 E8 00 03 06 00 0A 00 00 00 64 CRCl CRCh
                       ^id=10   ^hi=0x0000  ^lo=0x0064   (requester = 100)
Resp: 4D 10 03 E8 00 03 CRCl CRCh
```

**Turn it off again** with the **same** requester ID (`CMD_RELAY_CTRL_OFF` = 11 = `0x0B`):

```
Req:  4D 10 03 E8 00 03 06 00 0B 00 00 00 64 CRCl CRCh
                       ^id=11   ^hi=0x0000  ^lo=0x0064   (requester = 100)
Resp: 4D 10 03 E8 00 03 CRCl CRCh
```

> `HeatPumpControlRule` must be enabled (bit `1<<14` in the rules mask) for these commands to
> take effect — it is on by default. As with the boiler, cancelling only your own requester ID
> does not stop the relay if another requester (e.g. `MinTemperatureRule`) still asks for it.

**Verify:** read input reg 5 (`HEAT_PUMP_REQUESTS_REGISTER`) — the number of active requests:

```
Req:  4D 04 00 05 00 01 CRCl CRCh
Resp: 4D 04 02 00 01 CRCl CRCh      → 1 active heat-pump request
```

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

---

## 7. Repository layout

```
esp32_test02/
├── platformio.ini        # PlatformIO build configuration
├── context.md            # Older hand-written project notes (superseded by this README)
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
└── test/                 # (empty) unit tests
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
| `include/ICommandDispatcher.h` | Interface the engine implements: `dispatchCommand`, `registerTimer`, `disableRule`. |
| `include/RuleSetup.h` | `Command` struct + `CommandID` enum + `CommandRange` namespaces. **Single source of truth for command IDs.** |
| `include/ParameterRegistry.h`, `src/ParameterRegistry.cpp` | Config store: compiled defaults + NVS overrides, grouped by rule; thread-safe typed accessors; backs the Modbus config registers (200+) and override mask. |
| `include/RuleEngine.h`, `src/RuleEngine.cpp` | Command queue, rule slots, timers, mask management, aggregate state. |
| `include/MinTemperatureRule.h`, `src/MinTemperatureRule.cpp` | Heat-pump min-temperature rule. |
| `include/HighProductionYieldRule.h`, `src/HighProductionYieldRule.cpp` | PV-surplus heat-pump rule. |
| `include/HotWaterBoostRule.h`, `src/HotWaterBoostRule.cpp` | One-shot 65 °C boost. |
| `include/LegionellaRule.h`, `src/LegionlleaRule.cpp` | Anti-legionella cycle (note the `.cpp` filename typo: `LegionlleaRule.cpp`). |
| `include/LowTemperatureBoostRule.h`, `src/LowTemperatureBoostRule.cpp` | Boiler low-temperature boost. |
| `include/HeatPumpControlRule.h`, `src/HeatPumpControlRule.cpp` | Aggregates heat-pump relay requests. |
| `include/BoilerControlRule.h`, `src/BoilerControlRule.cpp` | Aggregates boiler temperature requests, ramps output, safety timeouts. |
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
3. Document it in §5 of this README.

**Add a new configurable parameter**

1. Add a `ParameterDescriptor` entry to the table in `src/ParameterRegistry.cpp`
   (`address = 200 + bitpos*8 + offset`, plus default/min/max/name).
2. Extend the matching struct in `ParameterRegistry.h` and its `getConfig<T>()`
   specialisation (in `ParameterRegistry.cpp`), then read it in the consumer.
3. If the value belongs to a lower/upper pair, add it to `validatePairs()`.
4. Document it in the config-register table in §5.

### Known quirks / gotchas

- The legionella implementation file is spelled `LegionlleaRule.cpp` (typo) while
  the header is `LegionellaRule.h` — the build relies on this exact name.
- `context.md` is an older set of notes; where it disagrees with this README or the
  code (e.g. holding-register addresses), **the code and this README win**.
- `BoilerControlRule` uses `CMD_BOILER_OFF` (value `90`) as its "idle / off"
  sentinel temperature.
- The Modbus command registers are cleared by the firmware immediately after a
  command is consumed.
- `Application::processLoop()` triggers an immediate sensor re-read
  (`requireSensorUpdate()`) whenever the active-rules mask changes.
- Rule IDs in use: `1` (MinTemperature), `2` (HighProductionYield), `4`
  (HotWaterBoost), `8` (Legionella), `16` (LowTemperatureBoost), `1<<14`
  (HeatPumpControl), `1<<15` (BoilerControl).


