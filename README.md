# Hoval HomeVent CAN-Zigbee Gateway (ESP32-C6 + MCP2515)

## Goal and Motivation

This project puts a **Seeed XIAO ESP32-C6** with **two MCP2515 CAN modules** between a **Hoval HomeVent** ventilation
unit and its **BG02 wall controller**, and exposes the ventilation to **Home Assistant over Zigbee**
(through Zigbee2MQTT). The ESP32-C6 is itself a Zigbee **router**, so it also strengthens your mesh.

From Home Assistant you can set the fan level and the humidity setpoint, toggle party mode, and read outdoor and
extract temperature, extract humidity, the actual fan modulation, the ventilation status and the operating mode.

The two CAN buses are separate: the ESP sits in the middle, acknowledges frames on both sides and forwards
traffic between them. You choose who is in charge with a switch:

| Mode | Behaviour |
|---|---|
| **BG02 control** (default at boot) | Transparent repeater. The BG02 is the master, the ESP only reads values and publishes them to Zigbee. |
| **ESP control** | The BG02 is blocked towards the HomeVent and the ESP sends the BG02's own 1 Hz control message with your fan, humidity and party values. It also works with **no BG02 connected**. |

Similar projects: [maxarndt/openknx-hoval-gateway](https://github.com/maxarndt/openknx-hoval-gateway) (the same
HomeVent, but bridged to KNX; the datapoint layer used here comes from its documentation) and the
[OpenKNX](https://github.com/OpenKNX/OpenKNX) ecosystem it builds on.

## System Overview

```
HomeVent ◄─CAN─► MCP2515 ◄─SPI─► ESP32-C6 ◄─SPI─► MCP2515 ◄─CAN─► BG02
                                    │
                                    │ Zigbee
                                    ▼
                     Home Assistant via Zigbee2MQTT
```

The two MCP2515 modules sit on two separate CAN buses.

## Hardware

| Part | Notes |
|---|---|
| Seeed XIAO ESP32-C6 | Zigbee router firmware |
| 2x MCP2515 CAN module | **8 MHz crystal** (check the number printed on the crystal; 16 MHz modules also exist), SPI. One per bus |
| Hoval HomeVent + BG02 | CAN, **50 kbit/s** |

### Wiring

Both MCP2515 modules share the SPI bus and have their own chip select and interrupt pin.

```
                         XIAO ESP32-C6
                      ┌─────────────────┐
  SPI SCK  ───────────┤ D8  (SCK)       │
  SPI MISO ───────────┤ D9  (MISO)      │
  SPI MOSI ───────────┤ D10 (MOSI)      │
                      │                 │
  MCP2515 #1  CS  ────┤ D3              │      HomeVent bus
              INT ────┤ D4              │
  MCP2515 #2  CS  ────┤ D5              │      BG02 bus
              INT ────┤ D6              │
                      └─────────────────┘

  MCP2515 #1 ── CANH/CANL ──► HomeVent CAN bus
  MCP2515 #2 ── CANH/CANL ──► BG02 CAN bus
```

| Signal | XIAO pin |
|---|---|
| SCK / MISO / MOSI (both modules) | D8 / D9 / D10 |
| MCP2515 #1, HomeVent: CS / INT | D3 / D4 |
| MCP2515 #2, BG02: CS / INT | D5 / D6 |

Notes:

- The firmware runs the MCP2515 in **normal mode** (it acknowledges frames). Each bus then has two nodes;
  check that each bus is terminated at both ends only.
- Check the supply and logic level of your MCP2515 boards: many modules are 5 V parts, while the ESP32-C6 is 3.3 V.
  Use 3.3 V compatible modules or level shifting.
- The HomeVent and the BG02 are on **two separate CAN buses**: do not connect the two sides together.

## Design Choice: Emulating the BG02's aa / bb / cc Registers

The HomeVent can be written to in two ways: a datapoint SET (`dp 40651` fan, `dp 40687` humidity), or the 1 Hz
control message that the BG02 wall controller sends, whose bytes `aa` (fan %), `bb` (humidity slider) and `cc`
(party state) the HomeVent applies within about a second. In ESP control this gateway uses the **second way, exactly
like the BG02**, and never writes the setpoint datapoints.

Why: a SET stores the value in the HomeVent, which means a write for every change (and for every re-send needed
to enforce it against the BG02). The BG02-style message is a plain control stream that the unit just follows, so
the setpoint is re-sent every second without writing a datapoint each time. This minimises a *potential* non-proven risk of wearing out
the HomeVent's flash memory. As a bonus it keeps the party mirror alive and makes party taps reliable.

The ESP32's own flash is protected the same way: its setpoints are stored in NVS only when they change, 10 s after the
last change, and never cyclically.

Note: the claim about the HomeVent's internal storage is a precaution, not something that was measured; the
firmware simply avoids the question by not issuing SETs.

## CAN connection

- 50 kbit/s, 29-bit identifiers. The MCP2515 modules use an **8 MHz crystal**: the firmware sets `MCP_8MHZ` together with `CAN_50KBPS`. If your modules have a 16 MHz crystal, change `CAN_CLOCK_SEL` to `MCP_16MHZ`, otherwise the bit rate is wrong and nothing is received.
- The gateway polls datapoints with GET (`1FE40A08`) every 300 ms and reads the answers on `1FD047FF`.
- In ESP control it emits the BG02 stream (`1F4007FF` + `1E8007FF`) every second.
  Party is a button tap injected in that stream and verified through the HomeVent mirror frame (up to 5 tries).

The full protocol notes (identifiers, datapoints, CRC, party tap, limits) are in [docs/protocol.md](docs/protocol.md).

## Zigbee interface to Home Assistant

The device joins Zigbee2MQTT as a router (`HOVAL-HV-C6`, manufacturer `DIY`). Install the converter
[z2m/hoval_homevent_esp32c6.mjs](z2m/hoval_homevent_esp32c6.mjs).

| Endpoint | Zigbee type | Meaning |
|---|---|---|
| 1 | analog output | Fan setpoint %, 0..100 (0 = standby) |
| 2 | analog output | Humidity setpoint %, 35..65 |
| 3 | on/off | Party mode |
| 4 | on/off | ON = ESP control, OFF = BG02 control |
| 5 | temperature + humidity | Extract air |
| 6 | temperature | Outdoor |
| 7 | analog input | Actual fan % |
| 8 | analog input | Ventilation status (dp 39652) |
| 9 | analog input | Operating mode (dp 40650) |
| 10 | analog output | Heartbeat from Home Assistant |

Safety behaviour:

- **Boot**: if no BG02 is seen within about 12 s, ESP control resumes from the setpoints stored in flash (never below
  15 % fan). With a BG02 present the gateway boots as a repeater.
- **Heartbeat**: Home Assistant writes endpoint 10 every 30 min
  ([homeassistant/heartbeat_automation.yaml](homeassistant/heartbeat_automation.yaml)). After 3 h without it, a
  gateway in ESP control falls back to BG02 control if a BG02 is connected, and returns to ESP control when the
  heartbeat is back. Without a BG02 it keeps the last setpoints.
- **Flash wear**: setpoints are stored only when they change, 10 s after the last change.

## Project Structure

```
.
├── README.md
├── LICENSE                          GPL-3.0
├── firmware/hoval_gateway/          Arduino sketch (ESP32-C6, Zigbee router)
├── z2m/                             Zigbee2MQTT external converter
├── homeassistant/                   Heartbeat automation
└── docs/protocol.md                 CAN protocol notes
```

## Building

1. Arduino IDE (or `arduino-cli`) with the **esp32 core 4.0.0 or newer** (built-in Zigbee support).
2. Install the library **mcp_can** (Cory J. Fowler, 1.5.1).
3. Board: XIAO ESP32-C6, **CDC On Boot = Enabled**, **Zigbee Mode = Zigbee ZCZR (coordinator/router)**,
   **Partition Scheme = Zigbee ZCZR 4MB**.
   CLI: `arduino-cli compile --fqbn esp32:esp32:XIAO_ESP32C6:CDCOnBoot=cdc,ZigbeeMode=zczr,PartitionScheme=zigbee_zczr firmware/hoval_gateway`
4. Flash. If the device never appears in Zigbee2MQTT, erase the flash once ("Erase All Flash Before Sketch Upload",
   or hold the BOOT button for 3 s) to remove stale Zigbee data, then enable permit join.
5. Copy the converter into Zigbee2MQTT's `external_converters` folder, restart it and pair the device.
6. Add the heartbeat automation to Home Assistant, replacing `<FRIENDLY_NAME>` with the Zigbee2MQTT device name.

Serial console (115200 baud): `mode esp|bg02`, `fan N`, `hum N`, `party on|off`, `st`, `nv`, `nvclear`, `hb`, `hbto <s>`, `zb reset`.

## Status and Warnings

- Tested on a real HomeVent: reading values, fan and humidity setpoints, party, mode switch and operation without a
  BG02. Not tested over very long periods without a heartbeat or without a BG02.
- Fan 0 % puts the unit into standby. Hoval recommends at least 15 % in winter; raise `FAN_MIN` (sketch) and
  `valueMin` (converter) if you want a floor.
- This is an unofficial interface. Use it at your own risk; it is not affiliated with or endorsed by Hoval.

## Roadmap

- [x] Repeater between HomeVent and BG02
- [x] Datapoint reading and writing
- [x] BG02 emulation (fan, humidity, party)
- [x] Zigbee router with Zigbee2MQTT converter
- [x] Boot logic, heartbeat and flash-wear protection
- [ ] Log the ventilation status over time to understand summer/winter behaviour
- [ ] Map the CoolVent (night cooling) parameters

## License

GNU GPL v3, see [LICENSE](LICENSE). The datapoint layer builds on the documentation of
[openknx-hoval-gateway](https://github.com/maxarndt/openknx-hoval-gateway) (GPL-3.0).
