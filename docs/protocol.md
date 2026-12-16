# Hoval HomeVent CAN protocol (as observed)

Everything here was reverse-engineered by sniffing a HomeVent and its BG02 wall controller at 50 kbit/s and verified
on a real unit. It is a field report, not a Hoval specification. The GET/RSP/SET datapoint layer is the TopTronic
protocol documented in [maxarndt/openknx-hoval-gateway](https://github.com/maxarndt/openknx-hoval-gateway); the BG02
control stream and the party button are additions found in this project.

## Framing

- 29-bit identifiers: `marker(7) | sender(11) | receiver(11)`. Marker bits 1..0: `3` single frame, `1` first, `0` middle, `2` last.
- Single frame data: `01 <payload>`. Multi-frame: first frame `(n<<3)|1, ctr, 6 bytes`, following frames `ctr, 7 bytes`.
  The payload ends with a CRC16 (poly `0x1021`, init `0xB006`, reflected in and out, big-endian), verified.
- Nodes: HomeVent `0x208`, BG02 `0x000` (sends to broadcast `0x7FF`). The gateway uses `0x481` without registration.

## Datapoint access (GET / RSP / SET)

| | ID | Data |
|---|---|---|
| GET | `1FE40A08` | `01 40 32 00 dpHi dpLo` |
| answer | `1FD047FF` | `01 42 32 00 dpHi dpLo value` (1 byte; temperatures: int16 big-endian, x0.1 degC) |
| SET | same as GET | `01 46 32 00 dpHi dpLo value`, echoed immediately |

A SET only sticks while BG02 -> HomeVent forwarding is blocked: with a BG02 forwarded, its `aa` byte overwrites the
fan setpoint within about 0.9 s. The HomeVent does not clamp values (101..255 are accepted), so clamp in the gateway.

### Datapoints used (function group 50, function number 0)

| dp | Name | Notes |
|---|---|---|
| 0 | outdoor temperature | |
| 37602 | extract temperature | |
| 37600 | extract humidity | % |
| 38606 | actual fan modulation | follows the setpoint in about 0.4 to 1.4 s |
| 39652 | ventilation status | 0 off, 1 normal, 2 VOC, 3 humidity, 4 frost protection, 5 CoolVent, 6 fault, 7 summer humidity, 8 stop |
| 40650 | operating mode | 0 standby, 1 week 1, 2 week 2, 4 constant, 5 eco |
| 40651 | normal modulation (fan setpoint) | writable, 0..100 accepted |
| 40687 | humidity setpoint | writable; low values (about <= extract humidity) switch the status to 3 (humidity) |

There is no dedicated summer/winter datapoint. The closest is the ventilation status (dp 39652): winter operation
shows up as 1/3/4, night cooling as 5 (CoolVent) or 7 (summer humidity). CoolVent parameters are not mapped.

## BG02 control stream (every 1 s, two frames)

| Frame | ID | Data |
|---|---|---|
| first | `1F4007FF` | `11 ctr 70 A8 00 00 68 04` |
| last | `1E8007FF` | `ctr aa bb cc dd crcH crcL` |

- `aa` fan setpoint in %, one to one. **`aa = 0` puts the unit in standby** (operating mode 4 -> 0, status 0 then 8).
- `bb` humidity slider, `humidity % = 35 + 0.3 * bb` (bb 0..100 gives 35..65 %).
- `cc` party state: `01` ON, `02` OFF (`03`/`05` transient).
- `dd` is `1` while the button is pressed.
- The HomeVent applies `aa`/`bb` within about one second: the BG02 is the master while its stream is forwarded.
  A gateway that emits the same stream itself (**ESP control**) drives the unit without any SET.

### HomeVent mirror (every 1 s)

ID `1FD047FF`, data `01 70 A8 00 00 69 01 xx` with `xx` = `01` party ON, `02` party OFF, `06` transient.
The mirror only exists while control messages reach the HomeVent.

### Party tap

A short press is `dd=1` followed 0.1 to 0.3 s later by `dd=0` (counter +0x40 / +0x41, CRC recomputed). A long press
(> 0.8 s) does nothing. The mirror flips within 0.1 to 0.45 s, the actual fan reaches 100 % after about 3 to 4.4 s.
About one tap in four is ignored without a running stream, so the gateway verifies via the mirror and retries (max 5).
With the gateway's own stream running, every tap worked on the first try.

## Library quirk

`mcp_can` 1.5.1 `sendMsgBuf()` returns `CAN_SENDMSGTIMEOUT` for 7 to 8 byte frames although they are queued.
Treat it as success, otherwise frames are duplicated.

## Known limits

- Hoval's own manual advises a minimum of 15 % in winter. The gateway allows 0 % (standby) by default; raise
  `FAN_MIN` in the sketch and `valueMin` in the converter if you want a floor.
- Long unattended runs without a BG02 and the behaviour of the HomeVent after hours without any control stream
  were not tested (90 s silence was fine).
- Bus termination (120 ohm at both ends of each bus only) must be checked on your installation.
