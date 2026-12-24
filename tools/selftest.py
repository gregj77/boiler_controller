import struct
import sys

from boiler_tool import crc16

KNOWN_FRAMES = [
    "4D 04 00 00 00 04 FF C5",
    "4D 04 00 00 00 08 FF C0",
    "4D 04 00 06 00 12 9E 0A",
    "4D 04 00 07 00 01 8E 07",
    "4D 04 00 0B 00 01 4E 04",
    "4D 06 00 C9 00 37 16 2E",
    "4D 03 00 F8 00 03 8A 36",
    "4D 03 01 4C 00 02 0A 2C",
    "4D 10 03 E8 00 03 06 00 03 00 00 00 08 C6 B2",
    "4D 10 03 E8 00 03 06 00 01 00 00 00 73 FF 51",
    "4D 10 03 E8 00 03 06 00 02 00 01 00 00 AB 74",
    "4D 10 03 E8 00 03 06 00 66 FF FF FD 44 CB FB",
]


def build(slave, pdu):
    body = bytes([slave]) + pdu
    crc = crc16(body)
    return (body + bytes([crc & 0xFF, (crc >> 8) & 0xFF])).hex().upper()


def main():
    ok = True
    for text in KNOWN_FRAMES:
        raw = bytes.fromhex(text.replace(" ", ""))
        computed = crc16(raw[:-2])
        on_wire = raw[-2] | (raw[-1] << 8)
        if computed != on_wire:
            ok = False
            print("CRC BAD   : %s (computed 0x%04X, wire 0x%04X)" % (text, computed, on_wire))
        else:
            print("CRC OK    : %s" % text)

    # Reconstruct documented *requests* and compare byte-for-byte.
    requests = [
        ("read input 0..3", build(77, struct.pack(">BHH", 0x04, 0, 4)), "4D0400000004FFC5"),
        ("read input 6..23", build(77, struct.pack(">BHH", 0x04, 6, 18)), "4D04000600129E0A"),
        ("write 201=55", build(77, struct.pack(">BHH", 0x06, 201, 55)), "4D0600C90037162E"),
        ("trigger 0x0008", build(77, struct.pack(">BHHB", 0x10, 1000, 3, 6)
                                 + struct.pack(">HHH", 3, 0, 8)), "4D1003E80003060003000000 08C6B2".replace(" ", "")),
        ("set-mask 0x0073", build(77, struct.pack(">BHHB", 0x10, 1000, 3, 6)
                                  + struct.pack(">HHH", 1, 0, 0x73)), "4D1003E800030600 01000000 73FF51".replace(" ", "")),
        ("clear-config 0x00010000", build(77, struct.pack(">BHHB", 0x10, 1000, 3, 6)
                                          + struct.pack(">HHH", 2, 0x0001, 0x0000)), "4D1003E800030600 0200010000 AB74".replace(" ", "")),
    ]
    for name, got, expected in requests:
        if got != expected:
            ok = False
            print("BUILD BAD : %-24s got %s want %s" % (name, got, expected))
        else:
            print("BUILD OK  : %-24s %s" % (name, got))

    print("SELFTEST", "PASS" if ok else "FAIL")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
