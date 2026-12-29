<h1 align="center">EchoGuard-8</h1>

<p align="center">
  <b>Eight GNSS receivers. One board. One trusted position.</b><br>
  An open hardware GNSS fusion array built around 8× ATGM336H receivers and an STM32F103,<br>
  with real-time outlier rejection and a single fused solution over SPI.
</p>

<p align="center">
  <a href="https://github.com/rmingon/EchoGuard-8/actions/workflows/tests.yml"><img alt="Tests" src="https://github.com/rmingon/EchoGuard-8/actions/workflows/tests.yml/badge.svg"></a>
  <img alt="License: CERN-OHL-S v2" src="https://img.shields.io/badge/license-CERN--OHL--S%20v2-blue">
  <img alt="Hardware: KiCad" src="https://img.shields.io/badge/hardware-KiCad-314CB0">
  <img alt="MCU: STM32F103C8" src="https://img.shields.io/badge/MCU-STM32F103C8-03234B">
  <img alt="RTOS: FreeRTOS" src="https://img.shields.io/badge/RTOS-FreeRTOS-6CB33F">
  <img alt="Build: PlatformIO" src="https://img.shields.io/badge/build-PlatformIO-F5822A">
  <img alt="Status: prototype" src="https://img.shields.io/badge/status-prototype-orange">
</p>

<p align="center">
  <img src="./prototype-board.jpg" alt="Assembled EchoGuard-8 prototype: eight ATGM336H receivers, each wired to its antenna by a U.FL cable, mounted in the 3D-printed dome" width="360">
  <img src="./prototype-antennas.jpg" alt="Top of the 3D-printed dome with the eight 6 × 20 mm ceramic patch antennas glued in a ring" width="360">
  <a href="https://certification.oshwa.org/fr000034.html">
    <picture>
      <source media="(prefers-color-scheme: dark)" srcset="docs/oshwa-certification-FR000034-white.svg">
      <img src="docs/oshwa-certification-FR000034.svg" alt="Certified open source hardware, OSHWA UID FR000034" height="56">
    </picture>
  </a>
</p>

<p align="center">
  <img src="./3d.png" alt="3D render of the EchoGuard-8 board" width="720">
</p>

<p align="center">
  <a href="#why-an-array">Why an array</a> ·
  <a href="#how-it-works">How it works</a> ·
  <a href="#live-dashboard">Live dashboard</a> ·
  <a href="#hardware">Hardware</a> ·
  <a href="#spi-interface">SPI interface</a> ·
  <a href="#arduino-library">Arduino library</a> ·
  <a href="#getting-started">Getting started</a> ·
  <a href="#roadmap">Roadmap</a>
</p>

---

## Why an array?

A single GNSS receiver gives you a position and asks you to trust it. When it suffers from
multipath, a weak antenna or a glitch, nothing tells you.

EchoGuard-8 runs **eight independent receivers side by side** and cross-checks them on every
GNSS epoch. That gives a host system three things a single receiver cannot:

| | |
| --- | --- |
| **Redundancy** | Any receiver can drop out. The fused solution keeps going with the others. |
| **Self-checking** | A receiver that drifts away from the consensus is detected, rejected, and benched if it keeps misbehaving. |
| **A trust signal** | Every output carries a status (`OK`, `DEGRADED`, `INTERFERENCE`, `NO_FIX`), the number of receivers used and their spread, so the host knows how much to rely on GNSS. |

Averaging also reduces the noise that is independent between receivers. Errors shared by all
of them (atmosphere, a jammer hitting every antenna) are not removed by averaging: for those,
the value of the array is in **detecting** the problem and telling the host.

## Highlights

- **8× ATGM336H** multi-constellation receivers, each with its own U.FL antenna input
- **STM32F103C8** running FreeRTOS: 3 hardware UARTs plus 5 timer-driven software UARTs
- **Epoch-aligned fusion**: only positions measured at the same GNSS instant are combined
- **Robust estimator**: median reference, HDOP-scaled outlier gate, inverse-variance weighting
- **Per-receiver health tracking** with automatic exclusion of faulty modules
- **C/N0 signal monitoring** on every receiver for interference diagnosis
- **32-byte CRC-protected SPI packet** for easy integration with a flight controller or SBC
- **Arduino library** with ready-to-run examples
- **4-layer PCB** with dedicated ground and power planes and per-module supply filtering
- **Live debug over SEGGER RTT**, no extra UART needed

## How it works

```mermaid
flowchart LR
    subgraph RX["8× ATGM336H"]
        direction TB
        G1["GNSS 1..3"]
        G2["GNSS 4..8"]
    end

    G1 -- "USART 1/2/3" --> P["NMEA parser<br>GGA · RMC · GSV"]
    G2 -- "software UART<br>TIM3, 4× oversampling" --> P

    P --> E["Epoch alignment<br>same UTC instant"]
    E --> M["Median reference<br>+ outlier gate"]
    M --> W["HDOP-weighted<br>average"]
    W --> S["Status and<br>health scoring"]

    S -- "SPI slave, 32-byte packet" --> H["Host<br>flight controller / SBC"]
    P -. "C/N0 per receiver" .-> D["RTT debug console"]
    S -.-> D
```

The fusion runs at 5 Hz and proceeds in five steps:

1. **Candidate selection.** A receiver is considered only if it has a valid fix, reported a
   position in the last 2 s, and is not currently benched by its fault score.
2. **Epoch alignment.** Fixes are grouped by the UTC time in their NMEA sentence (50 ms
   tolerance). The epoch reported by the most receivers wins, so positions measured at
   different instants are never mixed. A receiver that is one epoch late is skipped, not
   penalised.
3. **Outlier rejection.** The median latitude and longitude form a robust reference. A
   receiver is rejected when its horizontal distance to that reference exceeds
   `20 m + 15 m × HDOP` (clamped to 25..150 m).
4. **Weighted average.** The remaining receivers are combined with a weight of `1 / HDOP²`.
   Offsets are averaged around the median rather than absolute coordinates, which keeps
   single-precision floats exact to the centimetre.
5. **Status and health.** Each receiver carries a fault score that rises when it is rejected
   and decays when it agrees with the others. Above the limit, it is excluded from the
   solution. The result is then labelled:

| Status | Value | Meaning |
| --- | :---: | --- |
| `NO_FIX` | 0 | No usable receiver |
| `OK` | 1 | At least 4 receivers agree within 30 m, at most 1 rejected, average HDOP below 2.5 |
| `DEGRADED` | 2 | A solution exists but with reduced confidence |
| `INTERFERENCE` | 3 | 2 or more receivers rejected, spread above 80 m, or average HDOP above 5 |

### Signal monitoring

The firmware decodes the GSV sentences of every receiver and tracks its carrier-to-noise
density (C/N0) per constellation. The debug console prints, once per second, each receiver's
state and one summary line for the whole array:

```text
[gnss #3 U6 ] alive nmea=812 err=0 fix q=1 sats=9 hdop=0.95 lat=+48.8583000 lon=+2.2945000 cn0 top4=44.7 avg=40.2 max=47 trk=9/14 gps=6/9 bds=3/5
[cn0 array] modules=8 top4=43.9 min=41.2 (#5) max=45.8 (#2)
[fusion OK used=8 rej=0 hdop=98 res=142cm] lat=+48.8583012 lon=+2.2945004 alt=62.40m utc=12:35:19.000
```

`top4` is the mean of the four strongest satellites, a figure that barely depends on sky
geometry. If it drops on every receiver at once, interference is reaching all antennas. If it
is low on one receiver only, the cause is local: antenna, cable or routing.

### Live dashboard

A web dashboard shows the whole array in real time:

- **Sky view**: a 3D sky plot of every tracked satellite (GPS, BeiDou, GLONASS), with the
  antenna dome in the middle and each antenna coloured by its state. Dot size is the mean C/N0.
- **Earth view**: the same satellites placed on their line of sight around the globe.
- **Modules table**: fix, satellites tracked, HDOP, `top4` C/N0 and the offset of each
  receiver against its own reference.
- **Timeline**: the mean C/N0 drop over the last minutes (alarm threshold 3 dB), with a heatmap
  of the drop on each module.
- **Interference bearing**: each antenna on the dome faces a different direction, so the pattern
  of C/N0 drops across the eight receivers points to the source.

In the capture below, five receivers lost signal at once while the three facing the other way
stayed clean. The dashboard flags the interference and places the source at 228° ±23°
(south-west), even though the firmware fusion still keeps all eight receivers.

<p align="center">
  <img src="docs/dashboard-interference.png" alt="Dashboard sky view: five antennas marked as jammed, interference bearing estimated at 228 degrees plus or minus 23 degrees" width="860">
</p>

<p align="center">
  <img src="docs/dashboard-earth.png" alt="Dashboard earth view: satellites shown on their line of sight around the globe, all eight modules OK" width="860">
</p>

## Hardware

| PCB layout | Schematic |
| :---: | :---: |
| <img src="./pcb.png" alt="PCB layout" width="420"> | <img src="./schematic.png" alt="Schematic" width="420"> |

<p align="center">
  <img src="./3d.png" alt="3D render of the EchoGuard-8 board" width="720">
</p>

| | |
| --- | --- |
| **Receivers** | 8× ATGM336H, one U.FL antenna connector each |
| **MCU** | STM32F103C8T6 (Cortex-M3, 64 KB flash, 20 KB RAM) |
| **Stack-up** | 4 layers: signal / GND / +3.3 V / signal |
| **Supply** | Single regulated 3.3 V input, LC filter on every receiver |
| **Host link** | SPI slave on an 8-pin JST-SH connector (`J13`) |
| **Debug** | SWD header, reset and boot controls, one test point pair and one LED per receiver |
| **Storage** | One 24LC32 EEPROM on each receiver's I²C port |
| **Design tool** | KiCad |

### RF design choices

- A continuous ground plane directly under the top layer gives every RF trace a clean return path.
- Each receiver has its own filtered supply branch, so one module cannot inject noise into its neighbours.
- The MCU, the crystal and the SPI lines sit in the centre of the board, away from the antenna inputs on the edges.
- Antennas are remote (U.FL), so they can be placed where the sky view is best and away from noisy electronics.

### Receiver pin map

| Receiver | Reference | MCU RX pin | Link |
| :---: | :---: | :---: | --- |
| 1 | U1 | PB11 | USART3 |
| 2 | U4 | PA3 | USART2 |
| 3 | U6 | PB7 | USART1 (remapped) |
| 4 | U8 | PB9 | Software UART |
| 5 | U10 | PB13 | Software UART |
| 6 | U12 | PB15 | Software UART |
| 7 | U14 | PA5 | Software UART |
| 8 | U16 | PA7 | Software UART |

All receivers run at 19200 baud (switched from their factory 9600 at boot). The complete pin list is in [software/README.md](./software/README.md).

### ATGM336H at a glance

| Parameter | Value |
| --- | --- |
| Constellations | GPS, BeiDou, GLONASS, QZSS, SBAS |
| Positioning accuracy | ~2.5 m CEP |
| Cold start | < 35 s |
| Hot start | < 1 s |
| Update rate | Up to 10 Hz |
| Interface | UART (NMEA 0183) |
| Tracking current | ~26 mA |
| Operating temperature | -40 °C to +85 °C |

The full datasheet is included: [002176_ATGM336H.pdf](./002176_ATGM336H.pdf).

## SPI interface

EchoGuard-8 is an **SPI slave** (mode 0, MSB first). Each time the host asserts `SS`, the
board streams one 32-byte little-endian packet on `MISO`. The host can send a command on
`MOSI` in the same transaction, see below.

**Connector `J13` (JST-SH, 8 pins)**

| Pin | 1 | 2 | 3 | 4 | 5 | 6 | 7 | 8 |
| --- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| Signal | `+3.3V` | `+3.3V` | `GND` | `GND` | `SCK` | `MISO` | `MOSI` | `SS` (active low) |

Older boards with a 6-pin connector marked `J11` use another order: 1 `SS`, 2 `MOSI`, 3 `MISO`,
4 `SCK`, 5 `GND`, 6 `+3.3V`. Check the marking on your board before you power it.

**Packet layout**

| Offset | Type | Field | Description |
| :---: | :---: | --- | --- |
| 0 | `u32` | `magic` | `0x31464745`, ASCII `EGF1` |
| 4 | `u32` | `tick_ms` | Board uptime at the last fusion update |
| 8 | `i32` | `lat_e7` | Latitude, degrees × 10⁷ |
| 12 | `i32` | `lon_e7` | Longitude, degrees × 10⁷ |
| 16 | `i32` | `alt_cm` | Altitude, centimetres |
| 20 | `u16` | `avg_hdop_centi` | Average HDOP of the receivers used, × 100 |
| 22 | `u16` | `max_residual_cm` | Largest distance between a used receiver and the median, centimetres |
| 24 | `u8` | `status` | Fusion status, see the table above |
| 25 | `u8` | `used_modules` | Receivers used in this solution |
| 26 | `u8` | `rejected_modules` | Receivers rejected as outliers |
| 27 | `u8` | `has_fix` | 1 when the position is valid |
| 28 | `u8` | `commands_accepted` | Commands accepted since boot, mod 256 |
| 29 | `u8` | reserved | Zero |
| 30 | `u16` | `crc16` | CRC-16/CCITT-FALSE over bytes 0..29 |

**Commands**

The host sends a command in the first 8 bytes it clocks out on `MOSI` while reading a packet.
Anything else (all zeros for a plain read) is ignored. The command runs when `SS` rises, and
`commands_accepted` in the next packet goes up by one to acknowledge it.

| Offset | Type | Field | Description |
| :---: | :---: | --- | --- |
| 0 | `u32` | `magic` | `0x31434745`, ASCII `EGC1` |
| 4 | `u8` | `command` | `0x01`: reset the 8 GNSS receivers (shared nRESET, 10 ms pulse) |
| 5 | `u8` | `argument` | Zero |
| 6 | `u16` | `crc16` | CRC-16/CCITT-FALSE over bytes 0..5 |

**Timing**

The board builds the packet when `SS` falls and answers from an interrupt handler. Wait about
500 µs between asserting `SS` and the first clock edge, and start with a 100 kHz clock. The
solution is refreshed 5 times per second.

**Reading it from a Raspberry Pi**

`SS` is driven by hand here, because the Linux SPI driver gives no delay between chip select
and the first clock edge.

```python
import binascii
import struct
import time

import spidev
from gpiozero import DigitalOutputDevice

ss = DigitalOutputDevice(25, active_high=False, initial_value=False)  # SS on GPIO 25

spi = spidev.SpiDev()
spi.open(0, 0)
spi.no_cs = True
spi.mode = 0
spi.max_speed_hz = 100_000

ss.on()             # assert SS (drives the line low)
time.sleep(0.0005)  # let the board build the packet
packet = bytes(spi.xfer2([0] * 32))
ss.off()

(magic, tick_ms, lat_e7, lon_e7, alt_cm, hdop_centi, residual_cm,
 status, used, rejected, has_fix, commands, crc) = struct.unpack("<IIiiiHHBBBBBxH", packet)

if magic == 0x31464745 and crc == binascii.crc_hqx(packet[:30], 0xFFFF) and has_fix:
    print(f"{lat_e7 / 1e7:.7f}, {lon_e7 / 1e7:.7f}  alt {alt_cm / 100:.2f} m  "
          f"status {status}  {used} receivers used, {rejected} rejected")
```

## Arduino library

The [`EchoGuard8`](https://github.com/rmingon/EchoGuard8-Library) library reads the fused
solution from any Arduino board and handles the SPI timing, the CRC check and the decoding
for you.

```cpp
#include <EchoGuard8.h>

EchoGuard8 gnss(10);  // chip select pin

void setup() {
  Serial.begin(115200);
  gnss.begin();
}

void loop() {
  EchoGuard8Fix fix;
  if (gnss.read(fix) && fix.hasFix) {
    EchoGuard8::printDegrees(Serial, fix.latitudeE7);
    Serial.print(", ");
    EchoGuard8::printDegrees(Serial, fix.longitudeE7);
    Serial.print("  ");
    Serial.println(EchoGuard8::statusName(fix.status));
  }
  delay(1000);
}
```

It ships with four examples: `BasicRead`, `TrustMonitor` (status changes, link supervision,
LED), `Geofence` (distance to a home position with an alarm) and `PacketDump` (wiring
diagnostic). Wiring, API reference and troubleshooting are in the
[library repository](https://github.com/rmingon/EchoGuard8-Library#readme).

The library has its own repository and is included here as a git submodule. To fetch it with
the project, clone with `git clone --recurse-submodules`.

## Getting started

**You need:** an assembled board, 8 GNSS antennas with U.FL connectors, a regulated 3.3 V
supply, a J-Link compatible SWD probe, and [PlatformIO](https://platformio.org/).

```bash
git clone https://github.com/rmingon/EchoGuard-8.git
cd EchoGuard-8/software

pio run                      # build
pio run -t upload            # flash over SWD
python3 tools/rtt_read.py    # live debug console (SEGGER RTT)
```

### Web interface

A browser view of the sky and of the array, fed through the same J-Link probe:

```bash
cd web && npm install && cd ..                 # once
python3 software/tools/bridge.py               # live board
python3 software/tools/bridge.py --sim         # no board: simulated sky and jammer
```

Open <http://127.0.0.1:8008>. It shows every satellite on a 3D sky dome you can orbit, its C/N0
on each of the 8 antennas, the state of each receiver, and a timeline of the C/N0 drop per
receiver. An Earth view puts the same satellites around the globe: NMEA gives no range, so each
one sits on its line of sight at the nominal orbit radius of its constellation. A small map
follows the fused position and the position of each receiver; its background comes from
OpenStreetMap, so it needs an internet connection and sends the viewed area to their servers. When the whole array drops, the interference is flagged and its bearing is estimated
from which antennas of the tilted dome drop the most.

That bearing is coarse (a 45° sector at best), only works with the tilted dome
(`hardware/mechanical/antenna_dome.py`), and needs the dome heading and the module-to-pocket
wiring entered in the settings panel. With a fixed dome and an open sky, the sky calibration in
the same panel measures both from the satellites themselves.

Then connect `J13` to your host and start reading packets. Give the receivers a clear view of
the sky: a cold start takes around half a minute before the first fix.

## Built for FalconEdge

EchoGuard-8 is the positioning module of [FalconEdge](https://github.com/rmingon/Falcon-Edge),
a fixed-wing drone project. The eight antennas sit in a radial pattern in a dedicated bay on
top of the airframe.

<p align="center">
  <img src="./falcon-edge-support.png" alt="EchoGuard-8 antenna bay on the FalconEdge airframe" width="640">
</p>

## Project status

EchoGuard-8 is a prototype. The first board is fully assembled and its bring-up is done on the bench:

- The MCU runs at 72 MHz from the 8 MHz crystal, with a fallback to the internal oscillator
  (64 MHz through the PLL) if the crystal does not start.
- The receivers run at 19200 baud: the firmware switches them from their factory 9600 at boot
  with a `$PCAS01` command. NMEA output, commands and the shared reset line are checked.
- With the antennas in the 3D-printed dome, all eight receivers get a fix and the fused solution
  runs live in the [dashboard](#live-dashboard), including a first interference test with a
  bearing estimate.

Still to do: field validation against a reference receiver, PPS timing on receiver 6, and the
antenna dome on the airframe.

Build log with photos: [Hackaday.io](https://hackaday.io/project/204143-echoguard-8-8-receiver-gnss-fusion-board/log/254286-first-board-assembled-now-with-a-live-web-dashboard).

Known limitation of the current board revision: BOOT0 has no pull-down resistor. Fit the BOOT0
jumper to GND, or the MCU may start from system memory or SRAM instead of flash.

## Roadmap

- [ ] Use C/N0 as a fusion weight alongside HDOP
- [ ] Raise an interference flag in the firmware when C/N0 drops on all receivers at once
      (the dashboard already does it)
- [ ] Route one PPS signal to the host connector for precise timestamping
- [ ] Add speed and course to the SPI packet
- [ ] Publish field results against a reference receiver

## Repository layout

```text
hardware/              KiCad project: schematic and PCB
software/              PlatformIO firmware (STM32Cube HAL + FreeRTOS)
  ├─ src/              GNSS drivers, NMEA parser, fusion, SPI output
  ├─ include/          Public headers
  └─ tools/            RTT debug reader, bridge to the web interface
web/                   Browser interface: 3D sky view, receiver state, interference bearing
arduino/
  └─ EchoGuard8/       Arduino library for host boards (git submodule)
002176_ATGM336H.pdf    Receiver datasheet
docs/                  OSHWA certification mark (FR000034), dashboard captures
licence.md             CERN-OHL-S v2 licence text
```

## Contributing

Issues and pull requests are welcome, whether for the hardware, the firmware or the
documentation. If you build a board, share your results: field data from other locations is
especially valuable.

## License

EchoGuard-8 is released under the **CERN Open Hardware Licence Version 2, Strongly
Reciprocal** (CERN-OHL-S v2). See [licence.md](./licence.md) for the full text.

EchoGuard-8 is [certified open source hardware](https://certification.oshwa.org/fr000034.html) by
the Open Source Hardware Association, UID **FR000034**.
