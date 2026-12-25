# Modbus communication interface

Register-level contract for the boiler / heat-pump controller. Behaviour-level documentation
(architecture, rule inventory, NTC emulation, safety logic) lives in [README.md](README.md) —
this file is what a **PLC / SCADA programmer** needs.

| Section | Answers the question |
| :--- | :--- |
| [Connection](#connection) | How do I talk to the device? |
| [1. Status query](#1-status-query--live-state-fc-04) | Temperatures, display state, boiler setpoint / given temperature, heat-pump switch |
| [2. Rule state query](#2-rule-state-query-and-interpretation) | Which rules are enabled / running / latched, and how to read it |
| [3. Triggering and disabling rules](#3-triggering-and-disabling-rules-commands) | How to start, cancel, enable and disable rules |
| [4. Configuration](#4-configuration-reference-fc-03--06--16) | Every parameter group, its range and what it is wired to |
| [5. Raw protocol examples](#5-raw-protocol-examples) | Ready-to-copy frames |
| [6. Troubleshooting](#6-troubleshooting-matrix) | Symptom → register to check → cause |
| [7. Native serial console](#7-native-serial-console-transport-mode) | Switching the RS485 port between Modbus and a plain serial console |

## Connection

| Parameter | Value |
| :--- | :--- |
| Slave address | **77** (`0x4D`) |
| Physical layer | RS485 half-duplex, driver-enable on `DIR_PIN` = 18 |
| Serial format | **9600 8N1** (no parity, 1 stop bit) |
| ESP32 pins | RX 16, TX 17, DIR 18 (UART2) |
| Supported function codes | `03` read holding, `04` read input, `06` write single, `16` (`0x10`) write multiple |
| Word order | big-endian (standard Modbus) |

> **Modbus TCP (second transport)** — the *same* register map is also served on **TCP port 502**
> alongside the RS485 port, so a TCP master (e.g. the gRPC adapter) can talk to the device
> without an RS485 bus. It supports the same function codes — `03`/`04` reads and `06`/`16`
> writes — over a standard MBAP frame. The unit id in the MBAP header is ignored and echoed
> back, so any value (77 is conventional) is accepted. Writes take the same path as RTU:
> configuration registers (`200…334`) are validated by the parameter registry (a rejected
> value is visible as `0xFFFF` in register 25) and holding `1000…1002` is the command block.
> The device id (`21`/`22`) and the transport selector (`300`) are **not** writable over TCP.

**What lives where:**

| Address range | Access | Kind | Purpose |
| :--- | :--- | :--- | :--- |
| `0…27` | FC 04 (read only) | input | live state: temperatures, masks, per-rule state, write status |
| `0…3` | FC 04 (read only) | input | temperatures, heat-pump relay, boiler setpoint / given temperature |
| `4…5` | FC 04 (read only) | input | heating progress, heat-pump request count |
| `6…23` | FC 04 (read only) | input | **rule API**: running mask, enabled mask and 16 per-rule states — one request |
| `24…27` | FC 04 (read only) | input | config-override mask halves, config write status, last rejected command |
| `21`, `22` | FC 03 / 06 | holding | device identification |
| `200…334` | FC 03 / 06 / 16 | holding | configuration parameters (sparse: read each group separately) |
| `300` | FC 03 / 06 / 16 | holding | **transport mode selector**: `0` = Modbus RTU, `1` = native serial console (see §4.10) |
| `1000…1002` | FC 16 (write) | holding | command block |

Every value is a single 16-bit register. Only two values are wider and therefore split across
registers: the **32-bit command data** (`1001` high word + `1002` low word) and the **32-bit
config-override mask** (`24` low half + `27` high half).

All input registers are refreshed by the firmware **before** it replies, so one read frame returns
a coherent snapshot. Two reads taken at different times may of course differ (a rule may complete
in between).

---

## 1. Status query — live state (FC 04)

### Register map

| Register | Name (`ModbusDriver.cpp`) | Content |
| :--- | :--- | :--- |
| 0 | `TOP_TANK_TEMP_REGISTER` | Top probe: **packed** `status × 10000 + temp × 10` |
| 1 | `BOTTOM_TANK_TEMP_REGISTER` | Bottom probe: packed the same way |
| 2 | `BOILER_RELAY_REGISTER` | Heat-pump relay: `0` = off, `1` = on |
| 3 | `BOILER_TEMPS_REGISTER` | Boiler temperatures: **high byte** = requested setpoint °C, **low byte** = temperature fed to the boiler °C |
| 4 | `BOILER_PROGRESS_REGISTER` | Heating progress `0…100`, or `0xFFFF` after a safety stop |
| 5 | `HEAT_PUMP_REQUESTS_REGISTER` | Number of rules currently requesting the heat pump |
| 6 | `RUNNING_RULES_MASK_REGISTER` | Rules executing **right now** (see §2) |
| 7 | `ENABLED_RULES_MASK_REGISTER` | Rules the master allows to act (policy, persisted) |
| 8…23 | `RULE_STATE_BASE_REGISTER + bit` | Per-rule `RuleState` for rule bits 0…15, i.e. `8 + bit` (see §2) |
| 24 | `CONFIG_OVERRIDE_MASK_REGISTER` | Config-override mask, **low half** (rule groups, bits 0…15) |
| 25 | `CONFIG_WRITE_STATUS_REGISTER` | Last config write: `0x0000` = accepted, `0xFFFF` = rejected |
| 26 | `HOST_CMD_REJECT_REGISTER` | ID of the last command a master sent that was rejected (`0` = none) |
| 27 | `SYSTEM_OVERRIDE_MASK_REGISTER` | Config-override mask, **high half** (system groups, bits 16…31) |

> **The rule API is registers `6…23`** — running mask, enabled mask and the 16 per-rule states — so a
> single FC 04 request (`4D 04 00 06 00 12 9E 0A`, 36 data bytes) fetches *everything* about the
> rules and nothing else. Registers `4…5` (heating progress, heat-pump request count) sit directly
> before that block and `24…27` (config status, command reject) directly after it.

### 1.1 Tank temperatures (registers 0 and 1)

The temperature and the **display (LED) state** share one register:

```
status = value / 10000
temp   = (value % 10000) / 10.0        // °C
```

| `status` | Meaning (`TempReading`) |
| :--- | :--- |
| 1 | `Low` (cold) |
| 2 | `Medium` |
| 3 | `High` (hot) |
| 5 | `Error` — probe fault, temperature field is 0 |

The `Low`/`Medium`/`High` boundaries are configurable per probe (registers `328`–`331`, see §4) —
changing them moves this `status` field and the LEDs, nothing else.

| Value | Decodes to |
| :--- | :--- |
| `30456` (`0x76F8`) | status 3 (High), **45.6 °C** |
| `10225` (`0x27F1`) | status 1 (Low), **22.5 °C** |
| `50000` (`0xC350`) | status 5 (**Error**), probe fault |

> The temperature field is 10 bits, so it carries 0.0…102.3 °C. The firmware checks plausibility
> (0…95 °C **after** the calibration offset) and reports `Error` instead of a wrapped value, which
> is why a negative reading never appears here. On `Error` the associated rule-level trip
> (`CMD_TOP_SENSOR_ERROR` / `CMD_BOTTOM_SENSOR_ERROR`, IDs 201 / 202) is raised internally, which
> switches the boiler off and stops `BoilerControlRule` / `HeatPumpControlRule`.
>
> `Error` is **debounced**: it takes 5 consecutive invalid samples (≈5 s at the 1 Hz sampling rate)
> before the status flips and the trip is raised, so a single glitch neither shows up in the
> registers nor latches the rules. While the fault lasts, the register stays at `Error` and the
> report repeats once per 5 samples.

### 1.2 Boiler setpoint and the temperature given to the boiler (register 3)

The controller *emulates* the boiler's own NTC sensor (see README, "How the boiler output is
driven"), so register 3 reports two different things:

```
setpoint      = value >> 8        // requested temperature, aggregated (whole °C)
givenToBoiler = value & 0x00FF    // emulated NTC value the boiler is being fed (whole °C)
```

| Field | Meaning | Values |
| :--- | :--- | :--- |
| high byte (**setpoint**) | the **request**: the hottest of all active boiler requests (e.g. LowTempBoost asking 36 °C while HotWaterBoost asks 65 °C) | `25…85`, or **`90` = no request** |
| low byte (**givenToBoiler**) | what the boiler *thinks* it is producing: `top-probe − heat offset` (register `250`, default 10 °C), plus the `251` sensor calibration | `90` = idle/off, otherwise below the tank temperature |

* `90` is the **off sentinel in both fields**: with no heat demand the emulated sensor is driven to
  90 °C, so the boiler sees "already hot" and stops firing.
* With **no heat demand both fields read `90`** — the packed register is exactly `0x5A5A`. That idle
  value is set from **start-up** (the engine holds the off sentinel until a rule says otherwise) and
  is re-published on **every stop**, so register 3 never reports a power-on `0` — which the boiler
  would read as "heat at maximum".
* `setpoint ≥ 90` ⇔ **no active request** (every requesting parameter is capped at 89), so the high
  byte alone tells you whether anyone wants heat; a low byte of `90` means the boiler is being told
  "already hot" (idle, or a tank already at/above 90 °C with a small offset).
* Feeding a *lower* value drives *more* heat: 25 °C ≈ maximum firing, 65 °C a gentle fire, 90 °C off.
* Both fields are clamped to 100 on the wire; the low byte becomes `0` if `top probe − offset` goes
  negative (`0` = maximum firing) — e.g. top probe 20 °C with heat offset 30 would otherwise be −10.
* Every **change** of this register is traced on the console as
  `T: [MODBUS] reg 3 = 0x5a5a (setpoint 90 °C, given 90 °C)` (default TRACE level, §4.8), so the
  boiler link can be watched without a Modbus master attached.

### 1.3 Heat-pump switch and request count (registers 2 and 5)

| Register | Meaning |
| :--- | :--- |
| 2 | Physical relay state: `1` = the heat pump is switched on |
| 5 | How many rules are requesting it (e.g. `2` = `MinTemperatureRule` + `HighProductionYieldRule`) |

`HeatPumpControlRule` (bit 5) is the aggregator: with **one or more** active requests it closes the
relay, at `0` it opens it. Register 5 > 0 with register 2 = 0 means `HeatPumpControlRule` itself is
disabled or stopped — check its own state register `13` (`8 + 5`).

### 1.4 Heating progress (register 4)

`0…100` measured against the aggregated setpoint, relative to the temperature at the start of the
cycle. `0xFFFF` means the cycle ended in a **safety stop** (boiler sensor or efficiency timeout, or a
sensor-error trip — check the device log); it stays until a new cycle starts. A normal stop (cancel,
disable, `Completed`) publishes `0` together with the idle snapshot.

### 1.5 Recommended polling

**The whole input-register bank 0…27 is contiguous** — every address in that range is registered —
so one standard FC 04 request can fetch any sub-range, including all 28 registers at once. The
firmware refreshes the entire bank before replying, so a multi-register read is consistent, and the
125-register Modbus limit is nowhere near.

Nothing in the device depends on **how often** you poll: every register is refreshed by the firmware
as the data arrives, so your read interval only decides how fresh the copy you get is. A low-rate,
split plan is perfectly fine — e.g. the rule block `6…23` once every 5 minutes plus the temperatures
`0…5` once a minute is two small frames per minute, well inside any traffic budget, and it costs no
flash writes (those happen only when the *state* changes).

| Need | Frame (FC 04) | Registers |
| :--- | :--- | :--- |
| Boiler status core | `4D 04 00 00 00 04 FF C5` | 0…3 — both temperatures, heat-pump relay, boiler setpoint / given temperature |
| Status + counters | `4D 04 00 00 00 06 7E 04` | 0…5 — + heating progress and heat-pump request count |
| Status + rule masks | `4D 04 00 00 00 08 FF C0` | 0…7 — + running and enabled masks |
| Rule summary | `4D 04 00 04 00 04 BE 04` | 4…7 — progress, request count, running mask, enabled mask |
| **Rule API** (all rule data) | `4D 04 00 06 00 12 9E 0A` | 6…23 — running mask, enabled mask and all 16 per-rule states |
| Rule API + counters | `4D 04 00 04 00 14 BF C8` | 4…23 — the above plus progress and request count |
| Everything | `4D 04 00 00 00 1C FF CF` | 0…27 — all of the above in one frame (56 data bytes) |

The reply carries `2 × N` data bytes (e.g. `0x24` = 36 bytes for the 18-register rule block).

> This does **not** hold for the configuration block: holding registers `200+` are **sparse**, so a
> read range that spans a gap is answered with exception `02` — read one group per request (§4.1).

### 1.6 Multi-drop bus — this device among other Modbus slaves

The bus may carry several slaves; this one is a **pure listener** and cannot disturb the others:

* **Frames for other addresses are discarded before anything happens.** `ModbusSerial::receive()`
  checks the address first and returns `false` for anything that is neither the slave ID (`77`) nor
  `0xFF` — so no register is touched and **no reply is transmitted** (`sendPDU()` is only reached when
  that check passed).
* **Replies always carry `0x4D` as the first byte** (`sendPDU()` writes the slave ID), so the other
  devices ignore them exactly the same way this one ignores theirs.
* **The RS485 driver is enabled by hardware, only while transmitting** —
  `UART_MODE_RS485_HALF_DUPLEX` + `DIR_PIN` = GPIO 18 via `uart_set_pin()`; the library's own
  `txenPin` toggling is inactive (`txenPin = -1`, two-argument constructor). The transceiver therefore
  never holds the bus during somebody else's frame.
* Registers are **per device** — this device's register `1000` has nothing to do with another
  device's register `1000`.

**Address rules for a shared bus — and two traps in this library:**

| Rule | Why |
| :--- | :--- |
| Use **1…247**, all different | `77` is this device's *compiled* address (`#define SLAVE_ID 77`) |
| **Never use `255` (`0xFF`)** | the library treats `0xFF` as *broadcast*: a write addressed to another device that happened to use 255 would also be **executed here** (and not answered) |
| Address `0` (the spec's broadcast) is **ignored** here | `0 != 0xFF` and `0 != 77` → broadcast commands are *not* executed by this device |

**Practical checklist:** identical serial format on every device (**9600 8N1**), exactly one master,
no pipelining (the library reads "whatever is currently in the buffer" as one frame, so two
back-to-back frames can merge and the answer is lost — a retry is then needed), 120 Ω termination at
both trunk ends, common ground, short stubs, and expect noise in a boiler room (VFDs) — it is rejected
by the address + CRC check, but an occasional retry is normal.

> **One more way to be a good neighbour:** when the transport mode is `serial` (§4.10) this device
> sends **ASCII text** instead of Modbus replies. The other slaves discard it (foreign address, bad
> CRC), but it is still traffic on their wire. Provision over the USB console, or with this device
> alone on the trunk, and keep the native console off a bus that is in production.

**Which slave is this?** `4D 11 F4 EC` (FC 11, Report Server ID) answers with the ID byte `77`, and
`4D 03 00 15 00 02 DB C3` reads holding registers 21…22 = `0x0000, 0x004D`. Both are handy on a bus
with several devices.

---

## 2. Rule state query and interpretation

### 2.1 Three independent facts

Rule state is deliberately split into three registers — they answer three different questions:

| Register | Fact | Question it answers |
| :--- | :--- | :--- |
| **7** | **Enabled** mask (policy) | *"Which rules is the master allowing to act?"* |
| **6** | **Running** mask (state) | *"Which rules are executing right now?"* |
| **8 + bit** | per-rule **`RuleState`** | *"What exactly is this rule doing — and why is it not running?"* |

**Running is always a subset of Enabled.** When a rule stops, only register 6 changes — register 7
keeps reflecting the master's intent.

### 2.2 Rule IDs and masks

A rule ID is a single bit (`1 << bit`); the same value is the bit used in every mask.

| Bit | Mask | Rule | Boot default | Class | What it does when triggered |
| ---: | :--- | :--- | :--- | :--- | :--- |
| 0 | `0x0001` | `MinTemperatureRule` | **ON** | heat pump | Heat pump on when the top probe ≤ register `200`, off at ≥ `201` |
| 1 | `0x0002` | `HighProductionYieldRule` | **ON** | heat pump | PV-surplus driven; run conditions and limits in registers `208`–`213` |
| 2 | `0x0004` | `HotWaterBoostRule` | OFF | boiler, **one-shot** | Requests register `216` (default 65 °C); **completes** once the top probe reaches it |
| 3 | `0x0008` | `LegionellaRule` | OFF | boiler, **one-shot** | Requests 75 °C, holds ≥ 70 °C for 15 min, then **completes** |
| 4 | `0x0010` | `LowTemperatureBoostRule` | **ON** | boiler | Requests register `233` when the top probe ≤ `232`; releases the request at ≥ `233` |
| 5 | `0x0020` | `HeatPumpControlRule` | **ON** | **hardware aggregator** | Closes the relay while ≥ 1 request is active. Disabling it is a permanent **kill-switch** for the heat pump (§3.5) |
| 6 | `0x0040` | `BoilerControlRule` | **ON** | **hardware aggregator** | Drives the emulated NTC sensor and the safety timeouts. Disabling it is a permanent **kill-switch** for the boiler (§3.5) |
| 7 | `0x0080` | `DebugRule` | OFF | **hardware, manual** | Manual debug override: raw pot step (`256`) + relay (`257`). Entered alone with `CMD_DEBUG_OVERRIDE` (ID 5), which disables every other rule. Not for normal operation |
| 8…15 | — | spare rule slots | — | — | No rule behind them; their state registers read `0` |
| 16 | `0x00010000` | *system / pseudo-rule* | — | configuration | **Not a rule** — it is the config group for display thresholds, sensor calibration and the log level. Only meaningful as a `CMD_CLEAR_CONFIG` bit |

> **State registers are `8 + bit`**: MinTemp `8`, HighProd `9`, HotWaterBoost `10`, Legionella `11`,
> LowTempBoost `12`, HeatPumpControl `13`, BoilerControl `14`, DebugOverride `15`. Rule bits 8…15
> have no rule behind them, so registers `16…23` always read `0`.

The boot default policy (`0x0073`) is MinTemp + HighProd + LowTempBoost + HeatPumpControl +
BoilerControl. It applies only until the first mask is ever sent; after that the master's mask is
persisted and reloaded.

> A rule added by a later firmware update starts **disabled** even if the stored mask was written
> before it existed. Send a mask with its bit set (or `CMD_TRIGGER_RULE`) to bring it in.

### 2.3 `RuleState` interpretation (registers 8…23)

One register per rule bit; register `8 + bit` holds the state of the rule at that bit
(Legionella = bit 3 → register 11).

| Value | State | Meaning | What to do |
| ---: | :--- | :--- | :--- |
| 0 | `Disabled` | Not enabled by policy (bit clear in register 7). Nothing runs, no trace. | Enable it with `CMD_SET_RULES_MASK` (or `CMD_TRIGGER_RULE`, which also enables) |
| 1 | `Idle` | Enabled but not executing — after `CMD_CANCEL_RULE` (and only that). | Re-run with `CMD_TRIGGER_RULE`. **Persisted**: a cancelled rule stays `Idle` across a reboot and does **not** start again by itself |
| 2 | `Running` | Enabled and executing right now. | Nothing — or stop it with `CMD_CANCEL_RULE` (keeps it enabled) |
| 3 | `Completed` | Finished its cycle normally and is **latched off** — a one-shot that already ran does not restart by itself, not even after a reboot. | Re-run with `CMD_TRIGGER_RULE`, or clear + re-set its bit in the policy mask |
| 4 | `Tripped` | Stopped by a **safety** action and latched off: sensor error (201 / 202 — remote or raised by a faulty probe), the boiler **sensor timeout** (`248`) or the **efficiency timeout** (`249`). | **Check the device log first**, then re-trigger. The enabled bit is still set — the policy is unchanged |

Interpretation rules that remove most doubt:

* `register 7` bit clear ⇔ `RuleState = 0` (`Disabled`). The enabled bit is the single source of
  truth for "may it act at all".
* `register 6` bit set ⇔ `RuleState = 2` (`Running`). Both are derived from the same rule object, so
  they can never disagree.
* `Idle` (1), `Completed` (3) and `Tripped` (4) are **persisted**: all three survive a reboot and are
  cleared by `CMD_TRIGGER_RULE`, or by clearing the rule's bit in the policy mask.
* Rule bits with no rule behind them (7…15) always read `0`.
* Bits you send that no rule owns are silently dropped — they never appear in register 7.
* A firmware update that changes the rule-bit layout discards the stored masks once (version guard),
  so the boot default policy applies again.

### 2.4 Worked example (Legionella cycle)

Legionella is bit 3, mask `0x0008`, register `11` = `8 + 3`. Start policy: `0x0073`.

| Phase | Reg 7 (enabled) | Reg 6 (running) | Reg 11 |
| :--- | :--- | :--- | :--- |
| Rule off (boot default) | `0x0073` | `0x0073` | `0` `Disabled` |
| Enable it (`CMD_SET_RULES_MASK` `0x007B`) | `0x007B` | `0x007B` | `2` `Running` |
| Cycle finished by itself | `0x007B` | `0x0073` | `3` `Completed` |
| Re-run (`CMD_TRIGGER_RULE` `0x0008`) | `0x007B` | `0x007B` | `2` `Running` |
| Abort (`CMD_CANCEL_RULE` `0x0008`) | `0x007B` | `0x0073` | `1` `Idle` **← survives a reboot** |
| Disable it (`CMD_SET_RULES_MASK` `0x0073`) | `0x0073` | `0x0073` | `0` `Disabled` |

Note how the **enabled** mask never drops the bit while the rule merely stops, and that only the
"disable" step clears it. The `Idle` from an abort is **persisted**: after a reboot that row still
reads `0x007B / 0x0073 / 1` — the cycle does not restart by itself.

### 2.5 Reading it

One FC 04 request for registers `6…23` (`4D 04 00 06 00 12 9E 0A`, 36 data bytes) returns the
running mask, the enabled mask and all 16 per-rule states — **the complete rule API, and nothing
else**. Read `4…23` (`4D 04 00 04 00 14 BF C8`) when you also want the heating progress and the
heat-pump request count in the same frame.

---

## 3. Triggering and disabling rules (commands)

The lifecycle model behind these commands (enabled vs running, the self-stop latches and their
persistence) is described in README §4, "Enabling / disabling rules remotely". This section is the
protocol side: exact commands, masks and frames.

**Which command do I need?** — all three act on rule *bits*, and each has a different permanence:

| Intent | Command | Rule state afterwards | Survives a reboot? |
| :--- | :--- | :--- | :--- |
| **Start / re-run** a rule now | `CMD_TRIGGER_RULE` (3) | `Running` (2) | — (it keeps running) |
| **Stop it now, but keep it allowed** to run | `CMD_CANCEL_RULE` (4) | `Idle` (1) | **yes** — it stays stopped |
| **Take it permanently out of service** | `CMD_SET_RULES_MASK` (1) **without** its bit | `Disabled` (0) | **yes** — the policy is stored |
| **Allow it again** | `CMD_SET_RULES_MASK` (1) **with** its bit | `Running` (2) — it starts immediately | yes |

There is no per-rule "enable/disable" command: the policy is always written as the **whole mask**, so
to disable one rule you have to read the current enabled mask (input register 7), clear that one bit
and write the result back (Recipe D). A disabled rule never appears in register 7 or 6 again, and
disabling it also clears any `Completed` / `Tripped` / `Idle` latch, so it comes back fresh when you
re-enable it.

**Declarative "full mask" workflow.** `SET_RULES_MASK` is a write of the *desired policy*, so a
master that always sends the whole mask gets clean, idempotent behaviour:

* a rule already in the target state is left **completely untouched** — no `onInit` / `onStop`, no
  timer reset, no state change, and the flash write is skipped as well (the engine compares the
  masks with what NVS already holds);
* `bit = 1` means "**allowed** to act", *not* "must be running now": a rule that finished
  (`Completed`), tripped (`Tripped`) or was cancelled (`Idle`) stays like that until you say
  otherwise;
* therefore a **one-shot is re-run by toggling its bit**: send the mask *without* the bit (→
  `Disabled`), then the mask *with* it (→ it starts again). Two ordinary mask writes — no
  `CMD_TRIGGER_RULE` needed, and because the policy is then the only thing that ever touches the
  aggregator bits, this workflow also keeps the §3.5 kill-switch airtight.

### 3.1 The command block

Three holding registers carry every command:

| Register | Name | Content |
| :--- | :--- | :--- |
| `1000` | `CMD_TYPE_REG` | Command **ID** (see §3.2); writing a **non-zero** ID is what triggers the command |
| `1001` | `CMD_HIGH_REG` | **High** word of the 32-bit signed data |
| `1002` | `CMD_LOW_REG` | **Low** word of the 32-bit signed data |

Procedure:

1. Write **all three registers in a single FC 16 frame** (start `1000`, quantity `3`, byte count `6`).
2. The Modbus task picks the block up on the next UART event, reassembles the 32-bit data
   (`(high << 16) | low`), dispatches the command and **clears `1000…1002` back to `0`**.
3. Because the ID register is the trigger, `1000 = 0` means "no command pending". Reading back
   `1000 = 0x0000` confirms your command was consumed.

> **Always write the three registers in one frame.** If the ID arrives in an earlier frame than the
> data (e.g. three separate FC 06 writes), the slave may consume the command with `data = 0`.

### 3.2 Host commands — the only IDs a master may send

| ID | Name | Data | Meaning |
| ---: | :--- | :--- | :--- |
| 1 | `CMD_SET_RULES_MASK` | rule mask | **Policy**: set which rules are enabled. Newly enabled rules start; newly disabled ones stop. Never restarts a latched rule. **This is how a rule is disabled permanently** — drop its bit and it stays disabled after a reboot. Persisted |
| 2 | `CMD_CLEAR_CONFIG` | 32-bit group mask | Reset the selected config groups to their compiled defaults (see §4.7) |
| 3 | `CMD_TRIGGER_RULE` | rule mask | **Start now** (enabling the rule if it was disabled / idle / latched). No-op for a rule that is already running. Persisted |
| 4 | `CMD_CANCEL_RULE` | rule mask | **Stop, keep enabled** → the rule goes to `Idle` and can be triggered again. **Persisted**: it stays stopped across a reboot |
| 5 | `CMD_DEBUG_OVERRIDE` | 0 | **Manual debug override** (`DebugRule`, bit 7): disable **every** other rule, start `DebugRule` alone and apply the pot step (`256`) + relay (`257`). Overwrites the policy — return to normal operation with `CMD_SET_RULES_MASK` (e.g. `0x0073`). Data is ignored |
| 102 | `CMD_NOTIFY_ENERGY_BALANCE` | signed W | Feed the grid power balance to `HighProductionYieldRule`: **negative = export** (may start the heat pump), **positive = import** (stops/blocks it) |
| 201 | `CMD_TOP_SENSOR_ERROR` | 0 | **Emergency stop** (remote trip) for the top probe |
| 202 | `CMD_BOTTOM_SENSOR_ERROR` | 0 | **Emergency stop** (remote trip) for the bottom probe |

Everything else belongs to internal rule/application IPC and is **rejected** by the audience check
(IDs 10, 11, 25…90 boiler ladder, 100/101 sensor notifications, 300…303 observability reports).
The rejected ID is reported in input register **26**, so a supervisory system can detect a
programming mistake.

The remote trips (201/202) are the one entry that is both host-sendable and raised internally on a
real probe fault: the boiler is driven to idle, the heat pump is switched off and
`BoilerControlRule` + `HeatPumpControlRule` end up `Tripped` (latched — re-trigger them after
checking the cause).

### 3.3 Effect matrix

| Command (ID) | Enabled mask (reg 7) | Running state (reg 6 / `RuleState`) | Latch (`Completed`/`Tripped`) | Persisted |
| :--- | :--- | :--- | :--- | :--- |
| `SET_RULES_MASK` (1) | set to the mask you send | newly enabled rules start (`Running`); newly disabled ones stop → `Disabled` | **cleared** when a bit is dropped, dropped latch included | yes |
| `TRIGGER_RULE` (3) | bit is added (enabled) | starts the rule → `Running`; no-op if already running | cleared → the rule runs again | yes |
| `CANCEL_RULE` (4) | unchanged | running rules stop → `Idle` | unchanged | **yes** (the rule stays stopped across a reboot) |
| `DEBUG_OVERRIDE` (5) | set to `0x0080` only (every other rule disabled) | `DebugRule` starts → `Running`; all others → `Disabled` | cleared for every other rule | **yes** (the narrowed policy is persisted) |
| `CLEAR_CONFIG` (2) | — | — | — | config overrides only (see §4.6) |

Practical consequences:

* To **re-run a one-shot** rule (HotWaterBoost, Legionella) use `CMD_TRIGGER_RULE` — no need to
  touch the policy mask.
* To **abort** a running cycle use `CMD_CANCEL_RULE`; the rule stays enabled, can be triggered
  again, and **stays stopped even after a power cycle** (that state is persisted).
* To **take a rule out of service** clear its bit with `CMD_SET_RULES_MASK`; that clears any latch
  (`Completed`, `Tripped` **or** a `stopped`/`Idle` from a cancel) and is the only way to do so other
  than re-triggering the rule.
* Disabling an aggregator (bit 5 `HeatPumpControlRule`, bit 6 `BoilerControlRule`) is a **permanent
  hardware kill-switch** for that device — see §3.5, including the one caveat about `CMD_TRIGGER_RULE`.

### 3.4 Recipes — verified frames

Every request below is for **slave 77** and carries the **CRC already computed**, so the frames can
be pasted straight into a terminal or a PLC test tool. The response to *every* command is the same
FC 16 echo (`4D 10 03 E8 00 03 0E 74`) — Modbus returns no command-specific result, so always
confirm through the input registers.

**A. Start / re-run a rule now** — `CMD_TRIGGER_RULE` (ID 3), Legionella (`0x0008`):

```
Req:  4D 10 03 E8 00 03 06 00 03 00 00 00 08 C6 B2
              1000    qty=3 bc=6  id=3 hi=0x0000 lo=0x0008
Resp: 4D 10 03 E8 00 03 0E 74

Verify (reg 11):  4D 04 00 0B 00 01 4E 04
Resp:             4D 04 02 00 02 29 3F      -> 2 = Running
```

Works from `Idle`, `Completed`, `Tripped` **and** `Disabled` — this command also enables the rule.

**B. Enable a rule by policy and start it** — `CMD_SET_RULES_MASK` (ID 1):

```
Read current policy (reg 7): 4D 04 00 07 00 01 8E 07
Resp:                        4D 04 02 00 73 E9 1B   -> 0x0073 (boot default)

OR in the Legionella bit:    0x0073 | 0x0008 = 0x007B

Write the new mask:          4D 10 03 E8 00 03 06 00 01 00 00 00 7B FE 97
Resp:                        4D 10 03 E8 00 03 0E 74

Verify (regs 4…7):           4D 04 00 04 00 04 BE 04
Resp (example values):       4D 04 08 00 2D 00 01 00 7B 00 7B BE 64
                             progress 45 % | requests 1 | running 0x007B | enabled 0x007B
```

**C. Abort a running cycle, keep the rule enabled** — `CMD_CANCEL_RULE` (ID 4):

```
Req:  4D 10 03 E8 00 03 06 00 04 00 00 00 08 73 72
Resp: 4D 10 03 E8 00 03 0E 74

Verify (reg 11):  4D 04 00 0B 00 01 4E 04
Resp:             4D 04 02 00 01 69 3E      -> 1 = Idle (enabled, not running)
```

**D. Disable a rule for good** — `CMD_SET_RULES_MASK` without its bit:

```
Req:  4D 10 03 E8 00 03 06 00 01 00 00 00 73 FF 51   (mask 0x0073)
Resp: 4D 10 03 E8 00 03 0E 74

Verify (reg 11):  4D 04 00 0B 00 01 4E 04
Resp:             4D 04 02 00 00 A8 FE      -> 0 = Disabled
```

**E. A one-shot that already ran (`Completed` latch)**

```
Verify (reg 11):  4D 04 00 0B 00 01 4E 04
Resp:             4D 04 02 00 03 E8 FF      -> 3 = Completed (latched, never restarts by itself)

Re-run:           4D 10 03 E8 00 03 06 00 03 00 00 00 08 C6 B2   (Recipe A)
```

**F. Feed the grid power balance** — `CMD_NOTIFY_ENERGY_BALANCE` (ID 102)

```
Exporting 700 W   (−700  = 0xFFFFFD44): 4D 10 03 E8 00 03 06 00 66 FF FF FD 44 CB FB
Importing 1500 W  (+1500 = 0x000005DC): 4D 10 03 E8 00 03 06 00 66 00 00 05 DC 89 B5
Resp:                                   4D 10 03 E8 00 03 0E 74
```

Keep sending while `HighProductionYieldRule` is enabled — at least every `watchdogTimeout`
(register 211, default 10 min). If the data stops, the watchdog stops the heat pump. Verify through
rule state register 9 (`8 + bit 1`) and thresholds 212 / 213.

**G. Remote trip (emergency stop)** — IDs 201 / 202

```
Top probe:     4D 10 03 E8 00 03 06 00 C9 00 00 00 00 5F 64
Bottom probe:  4D 10 03 E8 00 03 06 00 CA 00 00 00 00 1B 64
```

Effect:

* both aggregators stop with a safety reason — registers 13 (`HeatPumpControlRule`) and
  14 (`BoilerControlRule`) read `4` (`Tripped`) and stay latched across reboots;
* the heat-pump relay opens (register 2 = `0`) and the emulated boiler sensor is driven to the
  90 °C idle sentinel;
* register 3 snaps to the idle snapshot `0x5A5A` (setpoint `90` / temperature given to the boiler
  `90`) and register 4 reads **`0xFFFF`** — every stop publishes that snapshot, so no stale values
  from the finished cycle remain.

Re-arm both aggregators once the cause is cleared:

```
4D 10 03 E8 00 03 06 00 03 00 00 00 60 C7 5C     (CMD_TRIGGER_RULE, bits 5 + 6)
```

**H. Reset configuration overrides** — `CMD_CLEAR_CONFIG` (ID 2)

```
All groups        (0xFFFFFFFF): 4D 10 03 E8 00 03 06 00 02 FF FF FF FF FB 20
All rule groups   (0x0000FFFF): 4D 10 03 E8 00 03 06 00 02 00 00 FF FF FB 04
HighProd only     (0x00000002): 4D 10 03 E8 00 03 06 00 02 00 00 00 02 7B 75
System only       (0x00010000): 4D 10 03 E8 00 03 06 00 02 00 01 00 00 AB 74
Resp:                             4D 10 03 E8 00 03 0E 74
```

Verify with input registers 24 and 27 — the bits of the cleared groups disappear.

**I. Take every demand-producing rule out of service, keep hardware control** — policy mask `0x0060`:

```
4D 10 03 E8 00 03 06 00 01 00 00 00 60 BE 9C
```

Only the two aggregators (`HeatPumpControlRule` bit 5, `BoilerControlRule` bit 6) stay enabled, so
nothing requests heat — a "service / manual mode" mask. Restore the default policy with `0x0073`
(Recipe D).

**J. Manual debug override — raw pot step + relay** — `CMD_DEBUG_OVERRIDE` (ID 5), `DebugRule` (bit 7)

Two holding registers carry the values (**`256`** pot step `0…255`, **`257`** relay `0…1`); one command
then applies them and, at the same time, disables every other rule:

```
Write pot step (256 = 100):   4D 06 01 00 00 64 87 D1
Write relay on (257 = 1):     4D 06 01 01 00 01 16 3A
Apply / take over (id 5):     4D 10 03 E8 00 03 06 00 05 00 00 00 00 4F 74
Resp:                         4D 10 03 E8 00 03 0E 74

Verify state (reg 15):        4D 04 00 0F 00 01 0F C5   -> ... 00 02 29 3F   (2 = Running)
Verify policy (reg 7):        4D 04 00 07 00 01 8E 07   -> ... 00 80 B6 ... (0x0080, debug only)
```

Re-applying is just "write `256`/`257`, send `CMD_DEBUG_OVERRIDE` again" — the second trigger
re-reads both registers. `ID 5` ignores its data word. To leave debug mode send your normal policy
mask again (e.g. `0x0073`, Recipe D): the debug rule is stopped, the relay opens and the pot is
driven back to the idle (90 °C) position. **Caution:** the narrowed policy is persisted, so a
power-cycle while in debug leaves the device in debug until a new mask is sent.

### 3.5 Disabling an aggregator — hardware kill-switch

Disabling bit `5` (`HeatPumpControlRule`) or bit `6` (`BoilerControlRule`) is a legitimate and
**permanent** way to take that device away from every rule — the equivalent of a kill-switch for the
heat pump or the boiler. It is not just "the requests pile up": nothing else in the firmware is able
to drive the hardware.

| Disabled | Immediate effect | Why nothing can undo it |
| :--- | :--- | :--- |
| bit 5 — heat pump | the rule's `onStop()` releases the relay (pin back to its open-drain idle state) and reports the request count as `0` → **reg 2 = 0, reg 5 = 0** | `CMD_RELAY_CTRL_ON` is delivered only to rules that are `Running`, and `toggleHeatPump(true)` is called **only** by this rule |
| bit 6 — boiler | `stop()` drives the emulated NTC to the 90 °C off sentinel (pot step 232) and publishes the idle snapshot → **reg 3 = `0x5A5A`, reg 4 = 0** | `CMD_BOILER_*` is delivered only to `Running` rules, and `setOutputTemperature()` is called **only** by this rule (plus one forced 90 °C in `Application::setup()`) |

Both devices are additionally forced into the safe state at boot — the relay pin is released in the
`BoilerController` constructor, and `setup()` writes relay OFF + 90 °C before the engine starts
anything — so combined with the persisted policy the switch survives power cycles. Disabling bit 6
also removes the boiler's own safety supervision (sensor/efficiency timeouts); that is harmless
because nothing is being driven any more.

**Fingerprint of an active kill-switch** — the demand rules keep running, nothing actuates:

```
reg 6              → bits of the demand rules (e.g. 0x0013: MinTemp + HighProd + LowTempBoost)
reg 13 / reg 14    → 0 (Disabled)   <- the aggregators that would actuate that demand
reg 2              → 0              (heat-pump relay open)
reg 5              → 0              (no registered heat-pump requests)
reg 3 / reg 4      → 0x5A5A / 0     (boiler told "already at 90 °C")
```

**The one real caveat — `CMD_TRIGGER_RULE` re-enables.** `TRIGGER_RULE` (ID 3) is defined as "start
now, *enabling the rule if it was disabled*", so a trigger mask containing bit 5 or 6 **defeats the
kill-switch** — including the common habit of re-triggering a *full* mask (`0x007B`) just to re-run a
one-shot. Keep trigger masks to the bits you actually mean (e.g. `0x0008`), and treat
`CMD_SET_RULES_MASK` as the only command that may touch the aggregator bits.

**Releasing the kill-switch** — send `CMD_SET_RULES_MASK` *with* the bit; the rule starts
immediately. The demand rules are edge-triggered (they dispatch a request on the temperature
crossing, not continuously), so if one of them already believed its request was active,
`CMD_CANCEL_RULE` + `CMD_TRIGGER_RULE` on that rule makes it re-evaluate; the request then reaches
the now-enabled aggregator on the next temperature sample.

**Scope, honestly:** for the heat pump this is "nobody controls it" — the relay contact opens. For
the boiler the device only *emulates its NTC sensor*: holding it at 90 °C tells the boiler "no
demand", which removes our influence, but it does not cut the boiler's power or gas — a boiler with
its own programme can still fire for other reasons.

### 3.6 Operating patterns — a manual one-shot and a seasonal switch

**Manual "boost now": `HotWaterBoostRule`, bit 2, mask `0x0004`, state register `10`.** It is a
one-shot: on start it requests register `216` (default 65 °C) from the boiler and **completes**
(state register 10 → `3`) as soon as the top probe reaches that target.

| Way | Commands | Notes |
| :--- | :--- | :--- |
| **Push-button** (recommended) | keep bit 2 in the policy (e.g. `0x0077`) and send `CMD_TRIGGER_RULE` `0x0004` for every run | one frame per run, works from `Completed` / `Idle` / `Disabled`; the mask holds only bit 2, so it can never touch the aggregator kill-switch (§3.5) |
| **Strict mask model** | `SET_RULES_MASK` *without* bit 2, then *with* it | two frames, no other command needed |

```
Fire it (trigger):  4D 10 03 E8 00 03 06 00 03 00 00 00 04 C6 B7
Allow it (mask):    4D 10 03 E8 00 03 06 00 01 00 00 00 77 FE 92   (default policy + bit 2)
```

Verify with a single-register read of `8 + bit`: `4D 04 00 0A 00 01 1F C4` for the boost
(register 10) and `4D 04 00 0C 00 01 FF C5` for the seasonal rule (register 12) — `2` = running, `3` =
completed. Firing it on an already-hot tank completes it immediately (the first temperature
notification is already ≥ target), which is harmless.

**Seasonal switch: `LowTemperatureBoostRule`, bit 4, mask `0x0010`, state register `12`.** The
default policy `0x0073` already contains it, so a seasonal scheduler sends exactly two frames per
year:

```
Winter  (enable):   4D 10 03 E8 00 03 06 00 01 00 00 00 73 FF 51
Spring  (disable):  4D 10 03 E8 00 03 06 00 01 00 00 00 63 FE 9D   (0x0073 without bit 4)
```

Both are persistent, so the scheduler does not have to repeat them. Disabling the rule while it holds
a boiler request releases that request (the boiler goes idle unless another rule still asks for
heat).

| Policy mask | LowTemperatureBoost | HotWaterBoost allowed for manual runs |
| :--- | :--- | :--- |
| `0x0073` | **on** (winter) | no |
| `0x0063` | off (spring/summer) | no |
| `0x0077` | **on** | yes |
| `0x0067` | off | yes |

If you also want the boiler left completely alone in summer, drop bit 6 (its aggregator) as well:
`0x0023` = MinTemperature + HighProductionYield + HeatPumpControl only — keep in mind that this also
gives up the boiler's safety supervision (§3.5).

---

## 4. Configuration reference (FC 03 / 06 / 16)

### 4.1 Addressing and parameter groups

Runtime-tunable parameters live in a dedicated holding-register block managed by
`ParameterRegistry`, one 16-bit register per parameter:

```
address = 200 + (bitpos * 8) + offset          bitpos 0…15  = rule groups
                                              bitpos 16…31 = system / pseudo-rule groups
```

| Group | bitpos | Base | Registers | Count |
| :--- | ---: | ---: | :--- | ---: |
| MinTemp | 0 | 200 | 200, 201 | 2 |
| HighProd | 1 | 208 | 208…213 | 6 |
| HotWaterBoost | 2 | 216 | 216 | 1 |
| LowTempBoost | 4 | 232 | 232, 233 | 2 |
| BoilerControl | 6 | 248 | 248…251 | 4 |
| Debug | 7 | 256 | 256, 257 | 2 |
| System (display + calibration + log level) | 16 | 328 | 328…334 | 7 |

The block is **sparse**: addresses outside a group are not registered, so read one group per FC 03
request (a range that spans a gap returns a Modbus exception `02`). 8-bit parameters occupy the low
byte (high byte = 0); signed parameters (212, 213, 251, 332, 333) travel as 16-bit two's complement, and
the registry stores them as `int32` internally.

### 4.2 Parameter reference

`Type` — `u8` = low byte of the register, `i16` = signed 16-bit. `Effect` says what the value drives,
including the register it shows up in.

| Reg | Group (bitpos) | Parameter | Type / unit | Default | Range | Effect — what it is wired to |
| ---: | :--- | :--- | :--- | ---: | :--- | :--- |
| 200 | MinTemp (0) | Trigger temp | u8 / °C | 35 | 10…99 | `MinTemperatureRule` starts the heat pump when the **top** probe ≤ this (values down to `10` allow a real frost-protection setting). Must be **< 201** |
| 201 | MinTemp (0) | Target temp | u8 / °C | 45 | 25…99 | Heat pump is released when the top probe ≥ this. Must be **> 200** |
| 208 | HighProd (1) | Max tank temp | u8 / °C | 58 | 35…99 | `HighProductionYieldRule` stops its PV-surplus run when the tank reaches it |
| 209 | HighProd (1) | Min run time | u8 / min | 30 | 30…255 | Minimum run time once the heat pump was started (short-cycle protection) |
| 210 | HighProd (1) | Confirmation time | u8 / min | 5 | 5…255 | The surplus must persist this long before the rule starts the heat pump |
| 211 | HighProd (1) | Watchdog timeout | u8 / min | 10 | 3…255 | Maximum silence of `CMD_NOTIFY_ENERGY_BALANCE` (ID 102) before the rule stops the heat pump — keep your master sending faster than this |
| 212 | HighProd (1) | PV threshold | i16 / W | −700 | −10000…10000 | Balance ≤ this (negative = **export**) satisfies the "PV surplus" condition |
| 213 | HighProd (1) | Import limit | i16 / W | 1000 | −10000…10000 | Balance ≥ this (positive = **import**) stops / blocks the heat pump |
| 216 | HotWaterBoost (2) | Target temp | u8 / °C | 65 | 25…89 | `HotWaterBoostRule`: the boiler request it sends (→ reg 3 high byte) and the completion threshold — reaching it latches the rule `Completed` |
| 232 | LowTempBoost (4) | Trigger temp | u8 / °C | 30 | 20…88 | `LowTemperatureBoostRule`: requests the boiler when the top probe ≤ this. Must be **< 233** |
| 233 | LowTempBoost (4) | Target temp | u8 / °C | 36 | 25…89 | The boiler request value (→ reg 3 high byte); released at ≥ this. Must be **> 232** |
| 248 | BoilerControl (6) | Sensor timeout | u8 / min | 15 | 15…255 | `BoilerControlRule` safety: without a top-probe update for this long the boiler is driven to idle and the rule stops itself with `Tripped` (reg 14 = `4`, reg 4 = `0xFFFF`) |
| 249 | BoilerControl (6) | Efficiency timeout | u8 / min | 30 | 30…255 | Safety: if the top probe has not risen by ≥ 1.5 °C within this time from the start of a cycle, the boiler is stopped and the rule stops itself with `Tripped` (assumed boiler fault) |
| 250 | BoilerControl (6) | Heat offset | u8 / °C | 10 | 0…30 | Emulated NTC value = **top probe − this** (→ reg 3 low byte). `0` feeds the tank temperature itself, so the boiler sees no deficit and does not fire; higher = more aggressive firing |
| 251 | BoilerControl (6) | Sensor calib | i16 / °C | 0 | −10…10 | Per-installation calibration **added to** the emulated NTC value fed to the boiler (→ reg 3 low byte). Compensates the MCP41010 wiper + part tolerance when the boiler reads the emulated sensor a little low: `+2` raises what the boiler sees by ≈ 2 °C |
| 256 | Debug (7) | Pot step | u8 / step | 232 | 0…255 | `DebugRule` raw MCP41010 wiper step — **bypasses the °C mapping**. `0` = max firing (~25 °C), `232` ≈ 90 °C (boiler off), `255` = max resistance. Applied only while `DebugRule` is running (see `CMD_DEBUG_OVERRIDE`) |
| 257 | Debug (7) | Relay state | u8 / — | 0 | 0…1 | `DebugRule` heat-pump relay override: `0` = off, `1` = on. Applied only while `DebugRule` is running |
| 328 | System / Display (16) | Top cold→medium | u8 / °C | 35 | 35…99 | Top-probe `status` becomes `Medium` at ≥ this (the status field of reg 0). Must be **< 329** |
| 329 | System / Display (16) | Top medium→high | u8 / °C | 55 | 55…99 | Top-probe `status` becomes `High`. Must be **> 328** |
| 330 | System / Display (16) | Bottom cold→medium | u8 / °C | 25 | 25…99 | Bottom-probe `status` becomes `Medium` (reg 1). Must be **< 331** |
| 331 | System / Display (16) | Bottom medium→high | u8 / °C | 35 | 35…99 | Bottom-probe `status` becomes `High`. Must be **> 330** |
| 332 | System (16) | Sensor **top** offset | i16 / 0.1 °C | 0 | −200…200 | Calibration added to the top NTC reading **before** the plausibility check — moves reg 0, the LED status and every rule comparison (MinTemp, HighProd, LowTempBoost, the boiler emulation) |
| 333 | System (16) | Sensor **bottom** offset | i16 / 0.1 °C | 0 | −200…200 | Same for the bottom probe (reg 1) |
| 334 | System (16) | Log level | u8 / — | 5 | 0…6 | `ArduinoLog` verbosity on the **debug console** (UART0). Never affects the Modbus bus |

> **The HighProd timing parameters interact** (checked in `HighProductionYieldRule`): the surplus has
> to persist for the **confirmation time** (`210`) before the rule starts, and the **watchdog** (`211`)
> can only stop the heat pump **after** the **minimum run time** (`209`) has elapsed — so a short
> watchdog cannot cut a fresh cycle short, and `211 < 210` is *not* a problem. A coherent set around a
> 5-minute confirmation is `209 = 10`, `210 = 5`, `211 = 10` minutes, with the master sending the
> energy balance at least every ~5 minutes.
>
> The source of truth for this table is the `DESCRIPTORS[]` array in `src/ParameterRegistry.cpp`;
> the firmware also prints every effective value **once at boot** (`[CONFIG] Effective reg …`).

### 4.3 Validation (ACK / NACK)

* **Range** — each value must lie within its `[min…max]` range from §4.2. Several parameters accept
  values *below* their compiled default (heat offset `250`, watchdog `211`, targets `216`/`233`,
  limits `200`/`208`, log level `334`), and the signed parameters (`212`, `213`, `251`, `332`, `333`)
  accept negatives, so read the table instead of assuming the default is the floor.
* **Cross-parameter** — the lower value of a pair must be **strictly** smaller: `201 > 200`,
  `233 > 232`, `329 > 328`, `331 > 330`.
* **Rejected** write → the register is reverted to its previous value and input register **25** reads
  `0xFFFF`.
* **Accepted** write → input register **25** reads `0x0000`.

### 4.4 Write status and the FC 06 caveat

The FC 06 / FC 16 response only **echoes** what you sent; it is *not* an acceptance signal. The
firmware validates the register right after the response is transmitted (on the next UART event), so
a rejected value is visible in the **following** reply onwards:

```
Write:            4D 06 00 C9 00 37 16 2E          (register 201 = 55)
Read status:      4D 04 00 19 00 01 EE 01
Resp:             4D 04 02 00 00 A8 FE             -> 0x0000 accepted
                            ... FF FF A9 4E        -> 0xFFFF rejected
Read the value:   4D 03 00 C9 00 01 5A 38          (read-back of register 201)
```

### 4.5 Sensor temperature calibration (registers 332 / 333)

Both NTC channels can be trimmed with a **signed offset** so the reported value matches a reference
thermometer. This is deliberately the simplest correction and covers the common error sources: an
NTC/resistor spread around 10 kΩ, probe placement and thermal gradient, self-heating, ADC bias.

| Register | Sensor | Unit | Step | Range |
| :--- | :--- | :--- | :--- | :--- |
| 332 | tank **top** | 0.1 °C, signed | 0.1 °C | `−200…+200` |
| 333 | tank **bottom** | 0.1 °C, signed | 0.1 °C | `−200…+200` |

The value is tenths of a degree and **negatives travel as two's complement**, e.g. `−50` (−5.0 °C)
on the wire is `0xFFCE`.

```
Write 332 = +5.0 °C:  4D 06 01 4C 00 32 C6 38
Write 332 = −5.0 °C:  4D 06 01 4C FF CE 87 89
Read 332…333:         4D 03 01 4C 00 02 0A 2C
Reset both:           4D 10 03 E8 00 03 06 00 02 00 01 00 00 AB 74   (CLEAR_CONFIG, bit 16)
```

**Procedure** — hold the probe at a known, stable temperature (reference thermometer, ideally inside
the normal working range), read input register 0 or 1 and write the difference:

```
offset_tenths = (T_reference − T_read) * 10
```

The offset is applied **after** the β (Steinhart) conversion and **before** the plausibility check,
so a calibrated value outside 0…95 °C is reported as a sensor error instead of leaking a wrapped
value into the registers. One offset moves everything consistently: registers 0/1, the LED status
and every rule comparison.

How far does one offset get you? A ±1 % NTC/resistor spread shifts the reading by −0.19 °C (at 0 °C)
to −0.33 °C (at 90 °C), so a single offset set mid-range leaves ≤ 0.11 °C over the whole span
(±0.54 °C if the spread is ±5 %).

The **compiled default stays `0`** — a non-zero default would be wrong for the next board. A value
like `+3` (+0.3 °C) is only a *starting point* for a ±1 % spread: confirm it against a reference
thermometer and write the **measured** difference, which may just as well be negative.

### 4.6 Overrides and persistence

* An accepted write that **changes** a value is stored in NVS (namespace `boiler_cfg`, one key per
  register, e.g. `v250`) and reloaded at boot, so it survives power cycles.
* A write that **does not change** the value is accepted but **not** written to flash — safe to
  re-send a whole configuration block periodically.
* Input register **24** (bits 0…15, rule groups) and **27** (bits 16…31, system group) report which
  groups hold at least one override.
* A firmware update that changes the register layout — or merely **narrows** a range — discards the
  stored overrides on the first boot (the namespace carries a layout version `cfgver`), so a stale
  value can never come back holding something the new range would reject.
* Rule lifecycle state (`enabled` / `completed` / `tripped`) is persisted in a **separate** namespace
  (`boiler_rules`); `CMD_CLEAR_CONFIG` does not touch it.
* The **transport mode** (register `300`, §4.10) is persisted in a third namespace, `transport`
  (key `mode`), so it is not affected by `CMD_CLEAR_CONFIG` either.

### 4.7 Reset to defaults — `CMD_CLEAR_CONFIG` group masks

The data word of `CMD_CLEAR_CONFIG` (ID 2) is a **32-bit mask of config groups** — one bit per
group, using the same bit positions as §4.1:

| Bit | Group | Covers |
| ---: | :--- | :--- |
| 0 | MinTemp | 200, 201 |
| 1 | HighProd | 208…213 |
| 2 | HotWaterBoost | 216 |
| 4 | LowTempBoost | 232, 233 |
| 6 | BoilerControl | 248…251 |
| 7 | Debug | 256, 257 |
| 16 | System | 328…334 (display thresholds, calibration, log level) |

Handy masks (frames verified, see Recipe H): `0xFFFFFFFF` = everything, `0x0000FFFF` = all rule
groups, `0x00010000` = the system group, `0x00000002` = HighProd only. Cleared parameters revert to
their compiled defaults and their bits disappear from registers 24 / 27.

### 4.8 Log level (register 334)

| Register | Group (bitpos) | Parameter | Default | Range |
| ---: | :--- | :--- | ---: | :--- |
| 334 | System (16) | `ArduinoLog` level | 5 | 0…6 |

| Level | Name | Prints |
| ---: | :--- | :--- |
| 0 | `SILENT` | nothing — all diagnostics lost, use with care |
| 1 | `FATAL` | fatals only |
| 2 | `ERROR` | + errors (`E:`) |
| 3 | `WARNING` | + warnings (`W:`) |
| 4 | `INFO` | + notices (`I:`) — state changes |
| 5 | `TRACE` | + traces (`T:`) — **default** |
| 6 | `VERBOSE` | + `V:` (every sample, every tick) |

```
4D 06 01 4E 00 06 66 2F      (register 334 = 6, VERBOSE)
```

* Applied at boot and re-checked **once a second**, so a write takes effect within a second — no
  reboot needed.
* It controls the **debug console** on UART0. The Modbus bus on UART2 is never affected.
* Persisted like any other parameter; reset it with `CMD_CLEAR_CONFIG` bit 16 (back to `5`).
* Which level to use for what is described in README §9, "Logging policy".

### 4.9 Recommended configuration workflow

| Step | Action | Frame | Result to check |
| ---: | :--- | :--- | :--- |
| 1 | Read the override mask halves | FC 04, input regs 24 (+27) | which groups hold overrides |
| 2 | Read the current values | FC 03, one group per request | baseline |
| 3 | Optionally reset the groups you are about to write | `CMD_CLEAR_CONFIG` (Recipe H) | regs 24 / 27 clear |
| 4 | Write the new values | FC 06, or FC 16 for several registers | holding registers |
| 5 | Verify | input reg 25 + read-back | `0x0000`, expected values |

* Read **one group per request** — the config block is sparse and an unregistered address returns a
  Modbus exception.
* Do not re-send changing config values in a tight loop: every write that changes a value updates
  NVS flash. Re-writing the *same* value is cheap (no flash access) and always answers `0x0000`.
* A rejected value is reverted automatically, so a bad write cannot leave the controller in a broken
  state — it simply keeps the old value, which is why step 5 matters.

---

### 4.10 Transport mode — register 300

The RS485 port carries **exactly one protocol at a time**. Register `300` selects which one:

| Value | Mode | Behaviour |
| ---: | :--- | :--- |
| `0` | **Modbus RTU** (default) | normal slave operation — everything else in this document |
| `1` | **native serial console** | the port speaks the line protocol of §7; Modbus is off |

* **Write it like any parameter** — FC 06 (single) or FC 16 (multiple). The acknowledgement is
  sent *before* the switch, so a master always gets a clean reply and does not retransmit into a
  port that has already gone quiet. The write is only *reported* by the Modbus protocol
  (`ModbusDriver::pendingSwitch()`) and applied by `SerialProtocolManager`, so the policy that
  owns the port lives in exactly one place.
* **Read it back** with FC 03 — the value always reflects the live mode, whoever changed it.
* It is **persisted** in NVS (namespace `transport`, key `mode`), so the device comes back up in
  the mode it was left in.
* **Anything other than `1` is treated as `0`.** An unknown value can never leave the device
  silent on a bus it is supposed to serve.
* **Escape hatch:** the USB debug console (UART0, 115200 8N1) always speaks the §7 console, in
  *every* mode. `MODE MODBUS` typed there returns the device to Modbus RTU even if register `300`
  is wrong, the RS485 adapter died or the credentials were mistyped. **This is the reason the
  toggle cannot brick the board.**
* Register `300` is not a `ParameterRegistry` parameter: it sits in a gap of the sparse config
  block, is not covered by `CMD_CLEAR_CONFIG`, and does not appear in the override masks.

Verified frames:

| Action | Frame |
| :--- | :--- |
| Read the selector | `4D 03 01 2C 00 01 4A 33` |
| Switch to the native console | `4D 06 01 2C 00 01 86 33` |
| Switch back to Modbus | `4D 06 01 2C 00 00 47 F3` |

---

## 5. Raw protocol examples

All frames below are for **slave 77 (`0x4D`)** with the **CRC already computed**, so they can be
pasted into a test tool as-is. For a different payload, compute the CRC as usual (polynomial
`0xA001`, init `0xFFFF`).

### 5.1 Read live state (FC 04)

| Purpose | Request | Registers |
| :--- | :--- | :--- |
| Temperatures, relay, setpoint | `4D 04 00 00 00 04 FF C5` | 0…3 |
| Status + counters | `4D 04 00 00 00 06 7E 04` | 0…5 |
| Whole status (+ rule masks) | `4D 04 00 00 00 08 FF C0` | 0…7 |
| Rule summary | `4D 04 00 04 00 04 BE 04` | 4…7 — progress, requests, running, enabled |
| **Rule API (all rule data)** | `4D 04 00 06 00 12 9E 0A` | 6…23 |
| Rule API + counters | `4D 04 00 04 00 14 BF C8` | 4…23 |
| Everything (whole input bank) | `4D 04 00 00 00 1C FF CF` | 0…27 |
| Running mask | `4D 04 00 06 00 01 DF C7` | 6 |
| Enabled mask | `4D 04 00 07 00 01 8E 07` | 7 |
| One rule state (Legionella) | `4D 04 00 0B 00 01 4E 04` | 11 |
| Config override mask (low half) | `4D 04 00 18 00 01 BF C1` | 24 |
| Write status | `4D 04 00 19 00 01 EE 01` | 25 |
| Last rejected host command | `4D 04 00 1A 00 01 1E 01` | 26 |

Sample responses (values illustrative):

```
4D 04 02 00 73 E9 1B        enabled mask = 0x0073
4D 04 02 00 02 29 3F        rule state = 2 (Running)
4D 04 02 00 03 E8 FF        rule state = 3 (Completed)
4D 04 02 00 04 A9 3D        rule state = 4 (Tripped)
4D 04 02 00 00 A8 FE        write status = 0x0000 (accepted)
4D 04 02 FF FF A9 4E        write status = 0xFFFF (rejected)
4D 04 02 41 2E 18 B2        reg 3: setpoint 65 °C, given to boiler 46 °C
4D 04 02 C3 50 F8 32        reg 0: probe fault (status 5 = Error)
4D 04 02 00 0B E9 39        reg 26: command ID 11 was rejected
4D 04 08 00 2D 00 01 00 7B 00 7B BE 64    regs 4…7: progress 45 %, requests 1, running 0x007B, enabled 0x007B
```

### 5.2 Read configuration (FC 03)

| Group | Request | Registers |
| :--- | :--- | :--- |
| MinTemp | `4D 03 00 C8 00 02 4B F9` | 200…201 |
| HighProd | `4D 03 00 D0 00 06 CA 3D` | 208…213 |
| HotWaterBoost | `4D 03 00 D8 00 01 0A 3D` | 216 |
| LowTempBoost | `4D 03 00 E8 00 02 4A 33` | 232…233 |
| BoilerControl | `4D 03 00 F8 00 03 8A 36` | 248…250 |
| Debug (pot + relay) | `4D 03 01 00 00 02 CB FB` | 256…257 |
| System: display + calibration + log level | `4D 03 01 48 00 07 8B EE` | 328…334 |
| Sensor calibration only | `4D 03 01 4C 00 02 0A 2C` | 332…333 |
| Device identification | `4D 03 00 15 00 02 DB C3` | 21…22 (constant 0 + slave ID) |
| Command block (0 = consumed) | `4D 03 03 E8 00 01 0A 76` | 1000 |

### 5.3 Write a parameter (FC 06)

| Write | Request |
| :--- | :--- |
| 201 = 55 °C | `4D 06 00 C9 00 37 16 2E` |
| 212 = −750 W | `4D 06 00 D4 FD 12 07 63` |
| 216 = 65 °C | `4D 06 00 D8 00 41 C7 CD` |
| 233 = 36 °C | `4D 06 00 E9 00 24 56 29` |
| 250 = 15 °C | `4D 06 00 FA 00 0F E7 F3` |
| 256 = 100 (debug pot step) | `4D 06 01 00 00 64 87 D1` |
| 256 = 0 (debug pot, max firing) | `4D 06 01 00 00 00 86 3A` |
| 257 = 1 (debug relay on) | `4D 06 01 01 00 01 16 3A` |
| 332 = +5.0 °C | `4D 06 01 4C 00 32 C6 38` |
| 333 = −5.0 °C | `4D 06 01 4D FF CE D6 49` |
| 334 = 6 (VERBOSE) | `4D 06 01 4E 00 06 66 2F` |
| read back 212 | `4D 03 00 D4 00 01 CA 3E` |

### 5.4 Commands (FC 16, start `1000`, quantity `3`, byte count `6`)

| Command | Request |
| :--- | :--- |
| `SET_RULES_MASK` `0x007B` (default + Legionella) | `4D 10 03 E8 00 03 06 00 01 00 00 00 7B FE 97` |
| `SET_RULES_MASK` `0x0073` (boot default) | `4D 10 03 E8 00 03 06 00 01 00 00 00 73 FF 51` |
| `SET_RULES_MASK` `0x0060` (service mode) | `4D 10 03 E8 00 03 06 00 01 00 00 00 60 BE 9C` |
| `TRIGGER_RULE` `0x0008` (Legionella) | `4D 10 03 E8 00 03 06 00 03 00 00 00 08 C6 B2` |
| `TRIGGER_RULE` `0x0060` (both aggregators) | `4D 10 03 E8 00 03 06 00 03 00 00 00 60 C7 5C` |
| `CANCEL_RULE` `0x0008` | `4D 10 03 E8 00 03 06 00 04 00 00 00 08 73 72` |
| `DEBUG_OVERRIDE` (ID 5, takes over) | `4D 10 03 E8 00 03 06 00 05 00 00 00 00 4F 74` |
| `SET_RULES_MASK` `0x0080` (debug only) | `4D 10 03 E8 00 03 06 00 01 00 00 00 80 BF 14` |
| `CLEAR_CONFIG` all / rule groups / system / HighProd | `…00 02 FF FF FF FF FB 20` · `…00 02 00 00 FF FF FB 04` · `…00 02 00 01 00 00 AB 74` · `…00 02 00 00 00 02 7B 75` |
| `NOTIFY_ENERGY_BALANCE` −700 W / +1500 W | `…00 66 FF FF FD 44 CB FB` · `…00 66 00 00 05 DC 89 B5` |
| `TOP_SENSOR_ERROR` / `BOTTOM_SENSOR_ERROR` | `…00 C9 00 00 00 00 5F 64` · `…00 CA 00 00 00 00 1B 64` |

Response to **every** command:

```
4D 10 03 E8 00 03 0E 74      (start 1000, quantity 3)
```

### 5.5 Rejected command (audience check)

Sending an internal-only ID (e.g. `11` = `CMD_RELAY_CTRL_OFF`) is answered normally but ignored:

```
Req:  4D 10 03 E8 00 03 06 00 0B 00 00 00 40 27 45     (ID 11 = internal)
Resp: 4D 10 03 E8 00 03 0E 74                          (the block is consumed as usual)

Read the rejection record:  4D 04 00 1A 00 01 1E 01
Resp:                       4D 04 02 00 0B E9 39        -> register 26 = 11
```

### 5.6 Acceptance test — range reads and exception codes

Any Modbus master can check this in a couple of minutes. The input bank is **fully populated 0…27**,
so every sub-range of it is valid. Addresses are **plain 0-based** Modbus addresses — the
documentation convention `3xxxx` / `4xxxx` maps onto them as `- 30001` / `- 40001`.

| Request | Expected reply | To verify |
| :--- | :--- | :--- |
| `4D 04 00 00 00 04 FF C5` | `4D 04 08 <8 data bytes> <CRC>` | byte count `0x08`, registers 0…3 in order |
| `4D 04 00 00 00 08 FF C0` | `4D 04 10 <16 data bytes> <CRC>` | count `0x10` |
| `4D 04 00 06 00 12 9E 0A` | `4D 04 24 <36 data bytes> <CRC>` | count `0x24` — the rule API |
| `4D 04 00 04 00 14 BF C8` | `4D 04 28 <40 data bytes> <CRC>` | count `0x28` |
| `4D 04 00 00 00 1C FF CF` | `4D 04 38 <56 data bytes> <CRC>` | count `0x38` — the whole bank |
| `4D 03 00 C8 00 02 4B F9` | `4D 03 04 <4 data bytes> <CRC>` | config group MinTemp (200, 201) |
| `4D 03 00 CA 00 04 6A 3B` | `4D 83 02 01 26` | **exception 02** — `202`/`203` are not registered (config gap) |
| `4D 03 00 00 00 0A CB C1` | `4D 83 02 01 26` | **exception 02** — 0…9 only exist as *input* registers |
| `4D 04 00 00 00 7E 7E 26` | `4D 84 03 C2 D6` | **exception 03** — 126 registers is above the 125 limit |

(`<CRC>` on the data replies is computed by the master from the returned values; the exception replies
have fixed CRCs and are given in full.)

Invariants worth eyeballing in any status reply (they catch a stale or misplaced register):

* the reply's byte count is exactly `2 × N` (`0x08`, `0x10`, `0x24`, `0x28`, `0x38`);
* values come back in **ascending address order**, **high byte first** per register;
* registers 0/1: `status = value / 10000` ∈ {1 `Low`, 2 `Medium`, 3 `High`, 5 `Error`},
  `temp = (value % 10000) / 10.0` within 0…95 °C;
* register 3: `setpoint = value >> 8` (25…85, `90` = idle), `given = value & 0xFF`;
* register 6 (running) is always a **subset** of register 7 (enabled);
* register 4: `0…100`, or `0xFFFF` after a safety stop;
* registers 8…23: `0…4` (`RuleState`); the bits with no rule behind them read `0`;
* register 25: only `0x0000` or `0xFFFF`; register 26: `0` or a rejected command ID.

**Exception codes** the slave can return (`<function code> | 0x80`, then the code):

| Code | `MB_EX_…` | When |
| ---: | :--- | :--- |
| 1 | `ILLEGAL_FUNCTION` | function code not supported (only 03/04/06/16 are) |
| 2 | `ILLEGAL_ADDRESS` | a read range containing an **unregistered** address — a config gap, or a holding read of the input area |
| 3 | `ILLEGAL_VALUE` | reading more than **125** registers (`> 0x7D`), or an out-of-range value in a write |
| 4 | `SLAVE_FAILURE` | internal failure while building the reply |

Why the range reads are deterministic and not a guess: the firmware registers **every** input address
0…27, the library walks the requested range one address at a time and answers `ILLEGAL_ADDRESS` if a
single one is missing, `addIreg(N)` and a request for address `N` are mapped to the **same** internal
slot (`N + TRegister::IregOffset`), and the reply loop emits `2` bytes per register in ascending
order. The physical RS485 layer is the only part that needs a live master to confirm.

---

## 6. Troubleshooting matrix

| Symptom | Read first | Likely cause / fix |
| :--- | :--- | :--- |
| **Device answers nothing at all on RS485** | holding reg `300` | transport mode is `serial` — the port is running the console (§7), not Modbus. Open the USB console and send `MODE MODBUS`, or write `300` = `0` from another master |
| FC 06 reply looks fine but the value did not change | input reg 25 + read-back | rejected by range or pair validation (reg 25 = `0xFFFF`) — the register was reverted |
| A rule will not restart | reg `8 + bit` = 3 or 4 | `Completed` / `Tripped` latch → `CMD_TRIGGER_RULE` with its bit |
| A rule never runs at all | reg 7 bit, reg `8 + bit` = 0 | disabled by policy → `CMD_SET_RULES_MASK` with its bit set |
| Heat pump never switches on | regs 5, 2, state reg 13 | no active request, or `HeatPumpControlRule` disabled / stopped |
| Heat pump runs but the boiler does not fire | reg 3 low byte, reg 250 | no boiler request (low byte `90`) or heat offset `0` → no deficit for the boiler |
| Boiler keeps firing although the tank is warm | reg 4, reg 249, state reg 14 | efficiency timeout / safety stop — check the device log |
| Tank goes above the expected temperature | reg 3 high byte, requester states | another requester asks for more (HotWaterBoost `216`, Legionella 75 °C) — the aggregated request is the hottest |
| Temperature reads `50000` (`0xC350`) | regs 0 / 1 | `status 5 = Error`: probe out of range **after** calibration (0…95 °C) — check wiring, then `332` / `333` |
| Reported temperature is off by a constant | regs 0 / 1 vs. a reference | set the calibration offsets (§4.5) |
| `LowTemperatureBoostRule` oscillates | regs 232 / 233 | keep `233 > 232` with sensible hysteresis |
| Commands appear to be ignored | reg 1000 (= `0`?), reg 26 | the block was consumed; or the ID was rejected by the audience check |
| The PV rule stops by itself after a while | reg 211 | watchdog — send `NOTIFY_ENERGY_BALANCE` at least every `watchdogTimeout` minutes |
| Modbus exception `02` when reading config | requested range | unregistered address: the config block is sparse, read one group per request |
| Nothing happens after enabling a rule | reg 7 | the aggregators (bits 5, 6) are disabled — re-enable them (mask `0x0060` or the default `0x0073`) |
| Behaviour changed after a firmware update | regs 24 / 27 | the layout version guard discarded the stored config overrides and/or rule masks — re-apply them |
| Relay/pot never moves although the demand rules are `Running` | regs 13 / 14 (= `0`), reg 2, reg 5 | an aggregator is disabled — an active **kill-switch** (§3.5); re-enable it with `CMD_SET_RULES_MASK` including bit 5/6 |
| Debug override seems to do nothing | reg 15, reg 7, reg 1000 | `CMD_DEBUG_OVERRIDE` (ID 5) not consumed (reg 1000 ≠ 0) or the debug rule was not enabled; check reg 15 = `2` (`Running`) and reg 7 = `0x0080` |
| All normal rules stopped after a debug session | reg 7 | `CMD_DEBUG_OVERRIDE` narrowed the policy to `0x0080`; send your normal mask (e.g. `0x0073`) to restore |

---

## 7. Native serial console (transport mode)

With holding register `300` = `1` (§4.10) the RS485 port stops speaking Modbus and runs a plain
**line-based ASCII console**. The very same console is *always* available on the **USB debug
console** (UART0) — that is the escape hatch back to Modbus. Both are the same code
(`NativeConsole`, driven by `ConsoleProtocol` inside `SerialProtocolManager`); on UART0 it is only
polled when bytes are actually waiting, so an idle poll cannot disturb a half-typed RS485 line.

* Line format: ASCII, terminated by **`CR`, `LF` or `CRLF`** — Windows terminals differ in what
  they send (PuTTY a bare CR, PlatformIO's monitor a bare LF, "Both NL & CR" a CRLF). The **command
  word** is case-insensitive; the **arguments are passed through verbatim** (an SSID / passphrase
  keeps its case).
* Serial format: **9600 8N1** on RS485 — the same settings Modbus uses, so nothing has to be
  reconfigured when the mode flips. The USB console runs at **115200 8N1**.
* The RS485 driver-enable is handled by the UART hardware, so console replies leave the port
  correctly without any extra code.
* Maximum line length is **160 bytes**; a longer line is answered with `ERR line-too-long` and
  discarded.
* Nothing is transmitted until a command arrives — an idle device in this mode is silent.

| Command | Reply | Effect |
| :--- | :--- | :--- |
| `PING` | `PONG` | liveness check |
| `HELP` (or `?`) | command list | — |
| `INFO` | `INFO device=… mode=… ssid=… net=… ip=…` | device / transport / network summary |
| `MODE?` | `MODE=modbus` or `MODE=serial` | current transport mode |
| `MODE MODBUS` | `OK switching-to-modbus` | RS485 port back to Modbus RTU (register `300` → `0`) |
| `MODE SERIAL` | `OK switching-to-serial` | RS485 port to this console (register `300` → `1`) |
| `WIFI?` | `WIFI ssid=… passphrase=set\|empty enabled=0\|1 state=… ip=… rssi=…` | stored credentials (**never** the passphrase itself) + live link state |
| `WIFI SET <ssid> <passphrase>` | `OK` / `ERR …` | store credentials — SSID `1…32` bytes without spaces, passphrase = the rest of the line (`0…63` bytes, spaces allowed) |
| `WIFI CLEAR` | `OK` | forget the credentials and disable the link |
| `WIFI ON` / `WIFI OFF` | `OK` | enable / disable the network link |
| `NET?` | `NET state=… ip=… rssi=… host=…` | live link state and the mDNS name |
| `WATCHDOG?` | `WATCHDOG mode=off\|once\|repeat timeout=<min>min armed=0\|1 silent=<min>min` | comms-watchdog state |
| `WATCHDOG <minutes>` | `OK mode=repeat timeout=<min>min` | **repeat** every `<min>` while silent (clamped `5…1440`) |
| `WATCHDOG ONCE` / `REPEAT` / `OFF` | `OK` | pick the mode, keep the timeout |
| `OTA` / `OTA?` | `OTA password=set\|empty` | over-the-air update password state |
| `OTA <passphrase>` | `OK reboot-to-apply` / `ERR password-too-long` | store the OTA password (applies after a reboot) |
| `OTA CLEAR` | `OK` | forget the OTA password |
| `OTAPULL` / `OTAPULL ?` | `OTAPULL url=… token=set\|empty auto=on\|off version=… last=…` | GoWater pull-OTA status |
| `OTAPULL URL <base>` | `OK` / `ERR invalid-url` | agent base URL (`http://host:port`; empty resets to the default) |
| `OTAPULL TOKEN <token>` | `OK` / `ERR token-too-long` | agent token (empty clears it) |
| `OTAPULL AUTO ON` / `OFF` | `OK auto=on\|off` | periodic automatic update check (every 5 min) |
| `OTAPULL NOW` | `OK pull-requested` / `ERR busy` | check and update immediately |
| `VERSION` | `VERSION firmware=<x.y.z>` | compiled firmware version |
| `REBOOT` | `OK rebooting` | restart the controller |

Notes:

* `MODE MODBUS` **answers first and switches second**, so the acknowledgement is always visible
  before the port goes back to Modbus.
* The WiFi credentials live in their own NVS namespace (`net_cfg`) and are **not** Modbus
  registers — see README, *"Why the WiFi credentials are not Modbus registers"*. Storing them is
  all this firmware does today; the WiFi link itself is a separate step.
* Unknown command → `ERR unknown-command <TOKEN>`; unknown `WIFI` sub-command →
  `ERR unknown-wifi-command <TOKEN>`; malformed `WIFI SET` → `ERR usage: WIFI SET …`.

### 7.1 Worked session

Over the USB console (works in **every** mode — this is the recovery path):

```
> MODE?
MODE=modbus
> WIFI SET MyNet super secret passphrase
OK
> WIFI?
WIFI ssid=MyNet passphrase=set enabled=0
> WIFI ON
OK
> INFO
INFO device=boiler_controller mode=modbus wifi=enabled ssid=MyNet
> MODE MODBUS
OK switching-to-modbus
```

Over RS485, after switching the port with `4D 06 01 2C 00 01 86 33`:

```
> MODE?
MODE=serial
> MODE MODBUS
OK switching-to-modbus          <- the port is Modbus again after this line
```

### 7.2 Network (WiFi) setup

The WiFi link lives in its own NVS namespace (`net_cfg`) and is managed by `NetworkManager`
(station mode, auto-reconnect, mDNS). Nothing about it is a Modbus register — see README §5.1.

```text
> WIFI SET MyNet super-secret-pass
OK
> WIFI ON
OK
> NET?
NET state=connected ip=192.168.1.42 rssi=-54 host=watertank.local
```

* **`WIFI SET` only stores the credentials.** The link follows within about a second: the manager
  notices the change through a revision counter and applies it on its 1 Hz watchdog tick.
* **Order does not matter** — `WIFI SET` then `WIFI ON`, or the other way round, both end up
  connected once both are in place.
* `state` is one of `disabled`, `idle` (enabled but no credentials), `connecting`, `connected`,
  `no-ssid` (SSID not found), `auth-failed` (wrong passphrase), `lost` or `disconnected`.
* **Every attempt is narrated on the console**, with the reason taken from the driver status:

  ```text
  I: [NET] Connecting to SSID 'MyNet' (passphrase set) - attempt 1, station MAC 2C:CF:67:77:96:48
  W: [NET] Link state: authentication failed (check the passphrase)
  W: [NET] Retrying (attempt 2, reason: authentication failed (check the passphrase))
  I: [NET] Connected to SSID 'MyNet' (BSSID a4:2b:8c:11:22:33, RSSI -54 dBm)
  I: [NET] Address: ip 192.168.1.42 mask 255.255.255.0, gateway 192.168.1.1, dns 192.168.1.1
  I: [NET] mDNS responder up as watertank.local
  ```

  A state **change** is logged once (not once per tick), and the retry carries the attempt number,
  so a wrong passphrase does not scroll the console away.
* On connect the device announces itself over mDNS as **`watertank.local`**, so `ping watertank.local`
  works from the LAN without knowing the address.
* **What the link gives you today: reachability only.** The device joins the network and answers
  ping/mDNS; it serves no HTTP yet — the REST API is a separate step.
* The `1…32` byte SSID limit, the `0…63` byte passphrase limit and the "SSID must not contain
  spaces" rule come from the command parser, not from 802.11.

---

## Appendix — where the truth lives

| Topic | Source file |
| :--- | :--- |
| Register map, refresh order, packing | `src/ModbusDriver.cpp` (`#define`s + `initializeTaskLoop`, `packData`) |
| Command IDs, audience check, `RuleState` | `include/RuleSetup.h` |
| Config descriptors (address / default / range / signedness) | `src/ParameterRegistry.cpp` (`DESCRIPTORS[]`) |
| Config bit allocation and typed structs | `include/ParameterRegistry.h` |
| Rule lifecycle (enable / trigger / cancel, persistence, latches) | `src/RuleEngine.cpp` (`init`, `handleSetRulesMask`, `handleTriggerRules`, `handleCancelRules`) |
| Behaviour of each rule (thresholds, safety, NTC emulation) | [README.md](README.md), §4 |

Known limitations:

* Only the function codes listed on the first page are implemented; there is no FC 05/15 and no
  Modbus diagnostics sub-function.
* The config block is intentionally sparse — reading across a gap returns an exception.
* The live **NACK round trip** (writing an out-of-range value and reading register 25 back from a real
  master) has not been exercised on hardware yet; the validation logic itself is code-verified.
* A stopped rule keeps its state: `Idle`, `Completed` and `Tripped` are all persisted, so after a
  reboot the device never resumes a cycle that was stopped or cancelled before the power loss.
* The **input-register map was reordered** (see §1): the rule data now lives in `6…23`, progress and
  request count in `4…5`, the config-override mask halves in `24` / `27`. A master written against an
  older layout has to be re-mapped. The **holding** registers (device ID `21`/`22`, config
  `200…334`, commands `1000…1002`) and everything stored in NVS are unchanged.














