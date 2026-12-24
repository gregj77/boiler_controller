#!/usr/bin/env python3
"""Boiler / heat-pump controller  -  RS485 / Modbus RTU command-line tool.

A tiny, dependency-light Modbus RTU master for the ESP32 controller described in
../communication_interface.md. It speaks the documented register interface:
input registers 0..27 (FC 04), holding registers 200+ / 1000..1002 (FC 03/06/16).

Only pyserial is required:  pip install -r requirements.txt

Examples
--------
    python boiler_tool.py status
    python boiler_tool.py rules
    python boiler_tool.py config
    python boiler_tool.py monitor --interval 2
    python boiler_tool.py write 250 15              # boiler heat offset = 15 C
    python boiler_tool.py write 251 2               # boiler sensor calib = +2 C
    python boiler_tool.py trigger 0x0004            # re-run HotWaterBoost
    python boiler_tool.py set-mask 0x0073           # restore default policy
    python boiler_tool.py cmd 102 -700              # grid export 700 W
    python boiler_tool.py trip-top                  # emergency stop

Run `python boiler_tool.py --help` (or a subcommand with -h) for the full list.
"""
import argparse
import configparser
import os
import struct
import sys
import time

try:
    import serial
    import serial as _serial_mod          # for exception classes
except ImportError:                       # pragma: no cover - environment dependent
    serial = None
    _serial_mod = None


# ---------------------------------------------------------------------------
#  Device interface tables (mirror of communication_interface.md)
# ---------------------------------------------------------------------------

# Packed probe register:  value = status * 10000 + temp * 10
TEMP_STATUS = {1: "Low", 2: "Medium", 3: "High", 5: "Error"}

# Rule bit -> name (single bit, 1 << bit). Bits 7..15 are spare.
RULE_BY_BIT = {
    0: "MinTemperature",
    1: "HighProductionYield",
    2: "HotWaterBoost",
    3: "Legionella",
    4: "LowTemperatureBoost",
    5: "HeatPumpControl",
    6: "BoilerControl",
}

# RuleState enum (input registers 8..23).
RULE_STATE = {
    0: "Disabled",
    1: "Idle",
    2: "Running",
    3: "Completed",
    4: "Tripped",
}

# Host commands a master may send (register 1000).
HOST_COMMANDS = {
    1: "CMD_SET_RULES_MASK",
    2: "CMD_CLEAR_CONFIG",
    3: "CMD_TRIGGER_RULE",
    4: "CMD_CANCEL_RULE",
    102: "CMD_NOTIFY_ENERGY_BALANCE",
    201: "CMD_TOP_SENSOR_ERROR",
    202: "CMD_BOTTOM_SENSOR_ERROR",
}

# Config block: address -> (group, name, unit, is_signed)
CONFIG_DESCRIPTORS = {
    200: ("MinTemp", "MinTemp trigger temp", "degC", False),
    201: ("MinTemp", "MinTemp target temp", "degC", False),
    208: ("HighProd", "HighProd max tank temp", "degC", False),
    209: ("HighProd", "HighProd min run time", "min", False),
    210: ("HighProd", "HighProd confirmation time", "min", False),
    211: ("HighProd", "HighProd watchdog timeout", "min", False),
    212: ("HighProd", "HighProd PV threshold", "W", True),
    213: ("HighProd", "HighProd import limit", "W", True),
    216: ("HotWaterBoost", "HotWaterBoost target temp", "degC", False),
    232: ("LowTempBoost", "LowTempBoost trigger temp", "degC", False),
    233: ("LowTempBoost", "LowTempBoost target temp", "degC", False),
    248: ("BoilerControl", "Boiler sensor timeout", "min", False),
    249: ("BoilerControl", "Boiler efficiency timeout", "min", False),
    250: ("BoilerControl", "Boiler heat offset", "degC", False),
    251: ("BoilerControl", "Boiler sensor calib", "degC", True),
    328: ("System", "Display top cold->med", "degC", False),
    329: ("System", "Display top med->high", "degC", False),
    330: ("System", "Display bottom cold->med", "degC", False),
    331: ("System", "Display bottom med->high", "degC", False),
    332: ("System", "Sensor top offset", "0.1 degC", True),
    333: ("System", "Sensor bottom offset", "0.1 degC", True),
    334: ("System", "System log level", "-", False),
}

# Config block is sparse -> read one contiguous group per request.
CONFIG_GROUPS = [
    ("MinTemp", 200, 2),
    ("HighProd", 208, 6),
    ("HotWaterBoost", 216, 1),
    ("LowTempBoost", 232, 2),
    ("BoilerControl", 248, 4),
    ("System", 328, 7),
]

MODBUS_EXCEPTIONS = {
    1: "Illegal function",
    2: "Illegal data address",
    3: "Illegal data value",
    4: "Slave device failure",
}


def to_int(text):
    """Parse an int allowing 0x.. hex, 0b.. binary, or plain decimal."""
    try:
        return int(str(text), 0)
    except ValueError:
        raise argparse.ArgumentTypeError("not an integer: %r" % text)


def fmt_signed16(value):
    return value - 0x10000 if value >= 0x8000 else value


def signed_hex(value):
    v = value & 0xFFFF
    return "0x%04X (%d)" % (v, fmt_signed16(v))


# ---------------------------------------------------------------------------
#  Modbus RTU master
# ---------------------------------------------------------------------------

class ModbusError(Exception):
    """Base class for all transport / protocol errors."""


class ModbusTimeout(ModbusError):
    pass


class ModbusCrcError(ModbusError):
    pass


class ModbusExceptionResponse(ModbusError):
    """The slave answered with a Modbus exception (function | 0x80)."""

    def __init__(self, code):
        self.code = code
        super().__init__("Modbus exception %d (%s)" % (code, MODBUS_EXCEPTIONS.get(code, "unknown")))


def crc16(data):
    """Modbus CRC-16 (polynomial 0xA001, init 0xFFFF)."""
    crc = 0xFFFF
    for byte in data:
        crc ^= byte
        for _ in range(8):
            if crc & 1:
                crc = (crc >> 1) ^ 0xA001
            else:
                crc >>= 1
    return crc


def hexdump(prefix, data):
    print("%s %s" % (prefix, " ".join("%02X" % b for b in data)), file=sys.stderr)


class ModbusRTU:
    """Minimal Modbus RTU master (FC 03 / 04 / 06 / 16) over pyserial."""

    def __init__(self, port, baudrate=9600, bytesize=8, parity="N", stopbits=1,
                 slave_id=77, timeout=1.0, inter_frame_delay=0.05, retries=3,
                 rts_toggle=False, verbose=False):
        if serial is None:
            raise ModbusError("pyserial is not installed. Install it with: "
                              "python -m pip install -r requirements.txt")

        parity_map = {"N": serial.PARITY_NONE, "E": serial.PARITY_EVEN, "O": serial.PARITY_ODD}
        byte_map = {5: serial.FIVEBITS, 6: serial.SIXBITS, 7: serial.SEVENBITS, 8: serial.EIGHTBITS}
        stop_map = {1: serial.STOPBITS_ONE, 2: serial.STOPBITS_TWO}

        self.slave = slave_id
        self.timeout = timeout
        self.inter_frame_delay = inter_frame_delay
        self.retries = max(1, retries)
        self.rts_toggle = rts_toggle
        self.verbose = verbose

        self.ser = serial.Serial(
            port=port,
            baudrate=baudrate,
            bytesize=byte_map.get(bytesize, serial.EIGHTBITS),
            parity=parity_map.get(parity, serial.PARITY_NONE),
            stopbits=stop_map.get(stopbits, serial.STOPBITS_ONE),
            timeout=timeout,
            write_timeout=timeout,
        )

    def __enter__(self):
        return self

    def __exit__(self, exc_type, exc, tb):
        self.close()
        return False

    def close(self):
        try:
            if self.ser and self.ser.is_open:
                self.ser.close()
        except Exception:
            pass

    def _build_frame(self, pdu):
        body = bytes([self.slave]) + pdu
        crc = crc16(body)
        return body + bytes([crc & 0xFF, (crc >> 8) & 0xFF])   # CRC low byte first

    def _check_crc(self, frame):
        expected = crc16(frame[:-2])
        actual = frame[-2] | (frame[-1] << 8)
        if expected != actual:
            raise ModbusCrcError("CRC mismatch (got 0x%04X, expected 0x%04X)" % (actual, expected))

    def _read_exact(self, count):
        buf = bytearray()
        while len(buf) < count:
            chunk = self.ser.read(count - len(buf))
            if not chunk:
                break
            buf += chunk
        return bytes(buf)

    def _flush_input(self):
        try:
            self.ser.reset_input_buffer()
        except Exception:
            pass

    def _transact_once(self, pdu):
        request = self._build_frame(pdu)
        if self.verbose:
            hexdump("->", request)

        self._flush_input()
        if self.rts_toggle:
            self.ser.rts = True
        self.ser.write(request)
        self.ser.flush()
        if self.inter_frame_delay > 0:
            time.sleep(self.inter_frame_delay)
        if self.rts_toggle:
            self.ser.rts = False

        header = self._read_exact(2)
        if self.verbose and header:
            hexdump("<-", header)
        if len(header) < 2:
            raise ModbusTimeout("no reply (received %d of 2 header bytes)" % len(header))

        slave, func = header[0], header[1]
        if slave != self.slave:
            raise ModbusError("reply from slave 0x%02X, expected 0x%02X" % (slave, self.slave))

        if func & 0x80:                                     # exception reply
            rest = self._read_exact(3)
            if len(rest) < 3:
                raise ModbusTimeout("truncated exception reply")
            frame = header + rest
            self._check_crc(frame)
            raise ModbusExceptionResponse(rest[0])

        if func in (3, 4):                                  # read holding / input
            bc_byte = self._read_exact(1)
            if len(bc_byte) < 1:
                raise ModbusTimeout("truncated reply (no byte count)")
            byte_count = bc_byte[0]
            rest = self._read_exact(byte_count + 2)
            if len(rest) < byte_count + 2:
                raise ModbusTimeout("truncated reply body")
            frame = header + bc_byte + rest
            self._check_crc(frame)
            return frame

        if func in (6, 16):                                 # write single / multiple
            rest = self._read_exact(6)
            if len(rest) < 6:
                raise ModbusTimeout("truncated write reply")
            frame = header + rest
            self._check_crc(frame)
            return frame

        raise ModbusError("unexpected function code 0x%02X" % func)

    def _transact(self, pdu):
        last_error = None
        for attempt in range(1, self.retries + 1):
            try:
                return self._transact_once(pdu)
            except ModbusExceptionResponse:
                raise                                       # a real answer - retrying is pointless
            except (ModbusTimeout, ModbusCrcError, ModbusError) as err:
                last_error = err
                if self.verbose:
                    print("# attempt %d/%d failed: %s" % (attempt, self.retries, err),
                          file=sys.stderr)
                if attempt < self.retries:
                    time.sleep(0.05)
        raise last_error or ModbusError("no reply")

    def read_input_registers(self, address, count=1):
        frame = self._transact(struct.pack(">BHH", 0x04, address, count))
        byte_count = frame[2]
        return list(struct.unpack(">%dH" % (byte_count // 2), frame[3:3 + byte_count]))

    def read_holding_registers(self, address, count=1):
        frame = self._transact(struct.pack(">BHH", 0x03, address, count))
        byte_count = frame[2]
        return list(struct.unpack(">%dH" % (byte_count // 2), frame[3:3 + byte_count]))

    def write_register(self, address, value):
        self._transact(struct.pack(">BHH", 0x06, address, value & 0xFFFF))
        return True

    def write_registers(self, address, values):
        payload = b"".join(struct.pack(">H", v & 0xFFFF) for v in values)
        pdu = struct.pack(">BHHB", 0x10, address, len(values), len(payload)) + payload
        self._transact(pdu)
        return True

    def send_command(self, command_id, data=0):
        """Send a host command through the 1000..1002 command block (FC 16)."""
        value = data & 0xFFFFFFFF
        self.write_registers(1000, [command_id & 0xFFFF, (value >> 16) & 0xFFFF, value & 0xFFFF])
        return True


# ---------------------------------------------------------------------------
#  Decoding / pretty-printing
# ---------------------------------------------------------------------------

def mask_names(mask):
    names = [RULE_BY_BIT[b] for b in sorted(RULE_BY_BIT) if mask & (1 << b)]
    return ", ".join(names) if names else "-"


def fmt_packed_temp(value):
    status = value // 10000
    temp = (value % 10000) / 10.0
    if status == 5:
        return "probe ERROR"
    return "%.1f degC (%s)" % (temp, TEMP_STATUS.get(status, "status %d" % status))


def print_status(inputs, header=True):
    """inputs = input registers 0..7 (top, bottom, relay, boiler, progress, req, running, enabled)."""
    top, bottom, relay, boiler, progress, requests, running, enabled = inputs[:8]
    if header:
        print("== boiler controller @ %s ==" % time.strftime("%Y-%m-%d %H:%M:%S"))
    print("  Top probe     : %s" % fmt_packed_temp(top))
    print("  Bottom probe  : %s" % fmt_packed_temp(bottom))
    print("  Heat pump     : %s (%d request(s))" % ("ON" if relay else "OFF", requests))
    setpoint, given = (boiler >> 8), (boiler & 0xFF)
    sp_txt = "no request" if setpoint >= 90 else "request %d degC" % setpoint
    gv_txt = "idle/off (90)" if given >= 90 else "%d degC" % given
    print("  Boiler        : setpoint %s | given to boiler %s" % (sp_txt, gv_txt))
    print("  Progress      : %s" % ("safety stop (0xFFFF)" if progress == 0xFFFF
                                    else "%d %%" % progress))
    print("  Rules running : 0x%04X  [%s]" % (running, mask_names(running)))
    print("  Rules enabled : 0x%04X  [%s]" % (enabled, mask_names(enabled)))


def print_rules(regs):
    """regs = input registers 6..23 (running, enabled, then 16 per-rule states)."""
    running, enabled = regs[0], regs[1]
    states = regs[2:18]
    print("Rules running : 0x%04X  [%s]" % (running, mask_names(running)))
    print("Rules enabled : 0x%04X  [%s]" % (enabled, mask_names(enabled)))
    print()
    print("  Bit  Rule                    Mask    Enabled  State")
    print("  ---  ----------------------  ------  -------  ---------")
    for bit in range(16):
        mask = 1 << bit
        name = RULE_BY_BIT.get(bit)
        if name is None:
            if states[bit] == 0 and not (enabled & mask):
                continue                       # spare bit with nothing behind it
            name = "(spare)"
        print("  %2d   %-22s  0x%04X  %-7s  %s" % (
            bit, name, mask,
            "yes" if (enabled & mask) else "no",
            RULE_STATE.get(states[bit], "?")))


def read_config(bus):
    """Read every config group (sparse block -> one request per group)."""
    values = {}
    for _group, base, count in CONFIG_GROUPS:
        group_values = bus.read_holding_registers(base, count)
        for offset, raw in enumerate(group_values):
            values[base + offset] = raw
    return values


def print_config(values):
    print("Reg   Group            Parameter                    Value")
    print("----  ---------------  ---------------------------  ---------------------")
    for addr in sorted(CONFIG_DESCRIPTORS):
        if addr not in values:
            continue
        group, name, unit, signed = CONFIG_DESCRIPTORS[addr]
        raw = values[addr]
        if signed:
            text = "%d %s (0x%04X)" % (fmt_signed16(raw), unit, raw)
        else:
            text = "%d %s" % (raw, unit)
        print("%-4d  %-15s  %-27s  %s" % (addr, group, name, text))


def default_config_path():
    return os.path.join(os.path.dirname(os.path.abspath(__file__)), "modbus_config.ini")


# ---------------------------------------------------------------------------
#  Configuration + command line
# ---------------------------------------------------------------------------

def load_config(path):
    cfg = {
        "port": "COM4", "baudrate": 9600, "bytesize": 8, "parity": "N",
        "stopbits": 1, "timeout": 1.0, "rts_toggle": False,
        "slave_id": 77, "inter_frame_delay": 0.05, "retries": 3,
        "interval": 2.0, "_config_used": False,
    }
    if path and os.path.isfile(path):
        parser = configparser.ConfigParser()
        parser.read(path, encoding="utf-8")
        cfg["_config_used"] = True
        if parser.has_section("serial"):
            s = parser["serial"]
            cfg["port"] = s.get("port", cfg["port"]).strip()
            cfg["baudrate"] = s.getint("baudrate", cfg["baudrate"])
            cfg["bytesize"] = s.getint("bytesize", cfg["bytesize"])
            cfg["parity"] = s.get("parity", cfg["parity"]).strip().upper()[:1]
            cfg["stopbits"] = s.getint("stopbits", cfg["stopbits"])
            cfg["timeout"] = s.getfloat("timeout", cfg["timeout"])
            cfg["rts_toggle"] = s.getboolean("rts_toggle", cfg["rts_toggle"])
        if parser.has_section("modbus"):
            s = parser["modbus"]
            cfg["slave_id"] = s.getint("slave_id", cfg["slave_id"])
            cfg["inter_frame_delay"] = s.getfloat("inter_frame_delay", cfg["inter_frame_delay"])
            cfg["retries"] = s.getint("retries", cfg["retries"])
        if parser.has_section("monitor"):
            cfg["interval"] = parser["monitor"].getfloat("interval", cfg["interval"])
    return cfg


def build_parser():
    parser = argparse.ArgumentParser(
        prog="boiler_tool.py",
        description="RS485 / Modbus RTU tool for the boiler / heat-pump controller (slave 77).",
    )
    parser.add_argument("--config", default=default_config_path(),
                        help="INI config file (default: tools/modbus_config.ini)")
    parser.add_argument("--port", help="override the serial port, e.g. COM4")
    parser.add_argument("--baud", type=int, help="override the baud rate")
    parser.add_argument("--slave", type=int, help="override the Modbus slave id")
    parser.add_argument("-v", "--verbose", action="store_true",
                        help="dump raw request/reply frames to stderr")

    sub = parser.add_subparsers(dest="command", metavar="COMMAND")

    sub.add_parser("status", help="decode live state (input registers 0..7)")
    sub.add_parser("all", help="decode the whole input bank (0..27)")
    sub.add_parser("rules", help="decode the rule API (input registers 6..23)")
    sub.add_parser("config", help="read and decode every configuration register")
    sub.add_parser("id", help="read the device identification (holding 21..22)")

    p_read = sub.add_parser("read", help="read raw registers")
    p_read.add_argument("address", type=to_int)
    p_read.add_argument("count", type=to_int, nargs="?", default=1)
    p_read.add_argument("--holding", action="store_true",
                        help="read holding (FC 03) instead of input (FC 04)")

    p_write = sub.add_parser("write", help="write one holding register (FC 06)")
    p_write.add_argument("address", type=to_int)
    p_write.add_argument("value", type=to_int)

    p_mon = sub.add_parser("monitor", help="poll the status continuously")
    p_mon.add_argument("--interval", type=float, help="seconds between polls")

    p_cmd = sub.add_parser("cmd", help="send a host command by numeric id (FC 16)")
    p_cmd.add_argument("id", type=to_int)
    p_cmd.add_argument("data", type=to_int, nargs="?", default=0)

    p_trigger = sub.add_parser("trigger", help="CMD_TRIGGER_RULE (start rules now)")
    p_trigger.add_argument("mask", type=to_int)
    p_cancel = sub.add_parser("cancel", help="CMD_CANCEL_RULE (stop, keep enabled)")
    p_cancel.add_argument("mask", type=to_int)
    p_mask = sub.add_parser("set-mask", help="CMD_SET_RULES_MASK (policy mask)")
    p_mask.add_argument("mask", type=to_int)
    p_clear = sub.add_parser("clear-config", help="CMD_CLEAR_CONFIG (reset overrides)")
    p_clear.add_argument("mask", type=to_int, nargs="?", default=0xFFFFFFFF)
    p_energy = sub.add_parser("energy", help="CMD_NOTIFY_ENERGY_BALANCE (signed W)")
    p_energy.add_argument("watts", type=to_int)
    sub.add_parser("trip-top", help="CMD_TOP_SENSOR_ERROR (emergency stop)")
    sub.add_parser("trip-bottom", help="CMD_BOTTOM_SENSOR_ERROR (emergency stop)")

    return parser


def dispatch(args, bus, cfg):
    cmd = args.command

    if cmd == "status":
        print_status(bus.read_input_registers(0, 8))
        return 0

    if cmd == "all":
        regs = bus.read_input_registers(0, 28)
        print_status(regs[:8])
        print()
        print_rules(regs[6:24])
        print()
        print("  Config override mask low   : 0x%04X" % regs[24])
        print("  Config override mask high  : 0x%04X" % regs[27])
        print("  Last config write status   : %s" %
              ("accepted (0x0000)" if regs[25] == 0 else "REJECTED (0xFFFF)"))
        print("  Last rejected host command : %d" % regs[26])
        return 0

    if cmd == "rules":
        print_rules(bus.read_input_registers(6, 18))
        return 0

    if cmd == "config":
        print_config(read_config(bus))
        return 0

    if cmd == "id":
        values = bus.read_holding_registers(21, 2)
        print("Device id (holding 21..22): 0x%04X, 0x%04X  -> slave id %d"
              % (values[0], values[1], values[1]))
        return 0

    if cmd == "read":
        if args.holding:
            values = bus.read_holding_registers(args.address, args.count)
            kind = "holding"
        else:
            values = bus.read_input_registers(args.address, args.count)
            kind = "input"
        print("%s registers %d..%d:" % (kind, args.address, args.address + args.count - 1))
        for i, value in enumerate(values):
            print("  %-5d : 0x%04X  (%d)" % (args.address + i, value, fmt_signed16(value)))
        return 0

    if cmd == "write":
        bus.write_register(args.address, args.value)
        print("Wrote holding %d = %d (0x%04X)." % (args.address, args.value, args.value & 0xFFFF))
        time.sleep(0.1)                          # let the slave validate the write
        status = bus.read_input_registers(25, 1)[0]
        print("  Write status (reg 25)  : %s" % ("accepted (0x0000)" if status == 0
                                                   else "REJECTED (0xFFFF) - check the range"))
        readback = bus.read_holding_registers(args.address, 1)[0]
        print("  Register %d read-back : %d (0x%04X)" % (args.address,
                                                         fmt_signed16(readback), readback))
        return 0

    if cmd == "monitor":
        interval = args.interval if args.interval is not None else cfg["interval"]
        print("Polling every %.1f s - press Ctrl+C to stop." % interval)
        try:
            while True:
                print_status(bus.read_input_registers(0, 8))
                print()
                time.sleep(interval)
        except KeyboardInterrupt:
            print("stopped.")
        return 0

    if cmd == "cmd":
        bus.send_command(args.id, args.data)
        print("Sent command %d (%s), data %d." % (args.id, HOST_COMMANDS.get(args.id, "?"), args.data))
        return 0

    if cmd == "trigger":
        bus.send_command(3, args.mask)
        print("CMD_TRIGGER_RULE mask 0x%04X sent." % (args.mask & 0xFFFF))
        return 0

    if cmd == "cancel":
        bus.send_command(4, args.mask)
        print("CMD_CANCEL_RULE mask 0x%04X sent." % (args.mask & 0xFFFF))
        return 0

    if cmd == "set-mask":
        bus.send_command(1, args.mask)
        print("CMD_SET_RULES_MASK mask 0x%04X sent." % (args.mask & 0xFFFF))
        return 0

    if cmd == "clear-config":
        bus.send_command(2, args.mask)
        print("CMD_CLEAR_CONFIG mask 0x%08X sent." % (args.mask & 0xFFFFFFFF))
        return 0

    if cmd == "energy":
        bus.send_command(102, args.watts)
        print("CMD_NOTIFY_ENERGY_BALANCE %d W sent." % args.watts)
        return 0

    if cmd == "trip-top":
        bus.send_command(201, 0)
        print("CMD_TOP_SENSOR_ERROR sent (emergency stop).")
        return 0

    if cmd == "trip-bottom":
        bus.send_command(202, 0)
        print("CMD_BOTTOM_SENSOR_ERROR sent (emergency stop).")
        return 0

    print("Unknown command: %s" % cmd, file=sys.stderr)
    return 2


def main(argv=None):
    parser = build_parser()
    args = parser.parse_args(argv)
    if not args.command:
        parser.print_help()
        return 2

    cfg = load_config(args.config)
    if not cfg["_config_used"]:
        print("# note: config file '%s' not found, using built-in defaults" % args.config,
              file=sys.stderr)
    if args.port:
        cfg["port"] = args.port
    if args.baud:
        cfg["baudrate"] = args.baud
    if args.slave:
        cfg["slave_id"] = args.slave

    if serial is None:
        print("ERROR: pyserial is not installed. Install it with:\n"
              "  python -m pip install -r requirements.txt", file=sys.stderr)
        return 3

    if args.verbose:
        print("# port=%s baud=%d parity=%s slave=%d"
              % (cfg["port"], cfg["baudrate"], cfg["parity"], cfg["slave_id"]), file=sys.stderr)

    try:
        bus = ModbusRTU(
            port=cfg["port"], baudrate=cfg["baudrate"], bytesize=cfg["bytesize"],
            parity=cfg["parity"], stopbits=cfg["stopbits"], slave_id=cfg["slave_id"],
            timeout=cfg["timeout"], inter_frame_delay=cfg["inter_frame_delay"],
            retries=cfg["retries"], rts_toggle=cfg["rts_toggle"], verbose=args.verbose)
    except ModbusError as err:
        print("ERROR: %s" % err, file=sys.stderr)
        return 3
    except (OSError, serial.SerialException) as err:
        print("ERROR: cannot open serial port '%s': %s" % (cfg["port"], err), file=sys.stderr)
        return 1

    try:
        with bus:
            return dispatch(args, bus, cfg)
    except ModbusError as err:
        print("ERROR: %s" % err, file=sys.stderr)
        return 1
    except KeyboardInterrupt:
        return 130


if __name__ == "__main__":
    sys.exit(main())
