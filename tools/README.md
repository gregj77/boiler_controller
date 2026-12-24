# tools — Modbus RTU command-line tool

A small, self-contained Python master for talking to the boiler / heat-pump controller over
its RS485 / Modbus RTU interface. The register contract it speaks is documented in
[../communication_interface.md](../communication_interface.md); this tool builds the frames
itself, so its only third-party dependency is **pyserial**.

It is intentionally independent of the firmware build — run it from any machine with a serial
port (USB-RS485 adapter) to inspect or command the controller.

## Requirements

* Python 3.7+
* pyserial

```bash
python -m pip install -r requirements.txt
```

## Configuration

All defaults live in [`modbus_config.ini`](modbus_config.ini). Any of them can be overridden on
the command line (`--config`, `--port`, `--baud`, `--slave`).

| Section | Key | Default | Meaning |
| :--- | :--- | :--- | :--- |
| `serial` | `port` | `COM4` | serial port (`COM4`, `/dev/ttyUSB0`, …) |
| `serial` | `baudrate` | `9600` | must match the firmware |
| `serial` | `parity` / `bytesize` / `stopbits` | `N` / `8` / `1` | 9600 8N1 |
| `serial` | `timeout` | `1.0` | seconds to wait for a reply |
| `serial` | `rts_toggle` | `false` | set `true` only for adapters that need RTS asserted while transmitting |
| `modbus` | `slave_id` | `77` | the controller's Modbus address |
| `modbus` | `inter_frame_delay` | `0.05` | seconds between request and reply (RS485 turnaround) |
| `modbus` | `retries` | `3` | retries on timeout / CRC error |
| `monitor` | `interval` | `2.0` | poll interval for the `monitor` command |

## Usage

```bash
python boiler_tool.py status          # live state: probes, relay, boiler setpoint, masks
python boiler_tool.py all             # whole input bank 0..27, decoded
python boiler_tool.py rules           # rule API: enabled/running masks + per-rule state
python boiler_tool.py config          # every configuration register, decoded
python boiler_tool.py id              # device identification (holding 21..22)

python boiler_tool.py read 248 4      # raw input registers (FC 04)
python boiler_tool.py read 248 4 --holding   # raw holding registers (FC 03)

python boiler_tool.py write 250 15    # boiler heat offset = 15 C   (FC 06, verifies write)
python boiler_tool.py write 251 2     # boiler sensor calib = +2 C

python boiler_tool.py monitor --interval 2     # poll status until Ctrl+C

# rule policy / lifecycle (FC 16 command block)
python boiler_tool.py set-mask 0x0073          # CMD_SET_RULES_MASK (default policy)
python boiler_tool.py trigger 0x0004           # CMD_TRIGGER_RULE  (re-run HotWaterBoost)
python boiler_tool.py cancel 0x0008            # CMD_CANCEL_RULE   (stop, keep enabled)
python boiler_tool.py clear-config 0x00010000  # CMD_CLEAR_CONFIG  (reset a group)

# other host commands
python boiler_tool.py energy -700              # CMD_NOTIFY_ENERGY_BALANCE (export 700 W)
python boiler_tool.py cmd 102 -700             # same, by numeric id
python boiler_tool.py trip-top                 # CMD_TOP_SENSOR_ERROR (emergency stop)
python boiler_tool.py trip-bottom
```

Add `-v` to dump the raw request/reply frames to stderr, and `--port COMx` / `--baud …` /
`--slave …` to override the config file.

### Decoded values

* **Probe registers** `0`/`1` = `status × 10000 + temp × 10`, e.g. `30456` → `45.6 C (High)`.
* **Register 3** high byte = setpoint (request), low byte = temperature given to the boiler
  (`90` = idle / no request).
* **Masks** (registers `6`/`7`) are printed both as hex and as rule names.
* **Signed** config values (212, 213, 251, 332, 333) are decoded from two's complement.

## Self-test (no hardware needed)

`selftest.py` rebuilds the documented frames and checks the CRC against the verified examples
in `communication_interface.md`:

```bash
python selftest.py
```

## Caveats

* **One master only.** The firmware reads "whatever is in the UART buffer" as one frame, so do
  not run two tools against one adapter, and do not pipeline back-to-back frames.
* **9600 8N1** must match, and the RS485 bus wants 120 Ω termination at both ends.
* A rejected config write is answered normally; the tool checks input register `25` and the
  read-back so you see `REJECTED` immediately.
