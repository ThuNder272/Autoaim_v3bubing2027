# Gimbal V3 golden vectors

The v3 wire ABI is byte-oriented. Host-domain structs in `gimbal_v3_wire.h`
are never copied to or from the wire; every multi-byte value is explicitly
little-endian.

## Reference frame

The approved reference vector uses sequence `0x1234`, sender time
`0x01000000`, pose epoch `1`, flags `0x003B`, reference time
`0x01020000`, yaw `100000 urad`, pitch `-50000 urad`, yaw velocity
`200000 urad/s`, and zero for the remaining reference derivatives.

```text
A5 5A 03 01 20 00 34 12 00 00 00 01
01 00 3B 00 00 00 02 01 A0 86 01 00
B0 3C FF FF 40 0D 03 00 00 00 00 00
00 00 00 00 00 00 00 00 3D 7E 0D 0A
```

CRC-16/CCITT-FALSE covers byte offset 2 (`03`) through byte offset 43 (the
last payload byte), using polynomial `0x1021`, initial value `0xFFFF`, no
reflection, and xorout `0x0000`. The resulting CRC is `0x7E3D`, transmitted
little-endian as `3D 7E`. SOF (`A5 5A`), CRC, and tail (`0D 0A`) are excluded
from CRC coverage.
