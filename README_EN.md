# BMW F10 Instrument Cluster with Arduino Leonardo

Drive a real BMW F10 instrument cluster (tested with `9291416-01`) from a PC using **Arduino Leonardo + MCP2515**. Telemetry comes from **SimHub**, so it works with **ETS2 / ATS**, **Forza Horizon 4 / 5** and other SimHub-supported games.

Features: speed, tachometer (smooth, 50 Hz CAN updates), P/R/N/D/S/M gear + forward gear index, turn signals and hazards, handbrake, lights (incl. front fog/aux), fuel level, coolant and oil temperature, outside temperature, backlight brightness, drive mode, MPG bar, clock (`0x39E`), Check Control warnings (Auto Hold, neutral, overheat, Check Engine, 160 km/h, DSC, doors, TPMS), steering-wheel BC button and extended gateway keep-alive frames. For ETS2, paste the updated `simhub/custom_serial_message.js` (sends temperatures, brightness, gear index, fog/aux light and check-engine fields). Manual Serial Monitor test commands are listed in `firmware/f10_leonardo/f10_leonardo.ino`.

> Not affiliated with BMW AG. Use at your own risk.

## Hardware

- Arduino **Leonardo** (ATmega32u4)
- **MCP2515** CAN module, **8 MHz** crystal
- BMW F10 instrument cluster
- 12 V power supply (1 A or more)
- Wires

### Wiring

**MCP2515 → Arduino Leonardo:**

| MCP2515 | Leonardo |
|---|---|
| VCC | 5V |
| GND | GND |
| CS | D10 |
| SCK | ICSP-3 (D15) |
| SO (MISO) | ICSP-1 (D14) |
| SI (MOSI) | ICSP-4 (D16) |
| INT | not required |

> On Leonardo SPI is available only on the **ICSP** header, not on D11–D13.

**F10 cluster:**

| Cluster pin | Connection |
|---|---|
| 1, 2 | +12 V |
| 11 | +12 V wake-up |
| 7, 8 | GND |
| 6 | CAN-H → MCP2515 CANH |
| 12 | CAN-L → MCP2515 CANL |

Connect the 12 V PSU GND to cluster pins 7 and 8. Leonardo GND connects only to the MCP2515 GND.

![Wiring](docs/wiring_leonardo.png)

![F10 connector pinout](docs/pinout_bmw_f.jpg)

## 1. Flash Arduino Leonardo

1. Install [Arduino IDE](https://www.arduino.cc/en/software) and connect Leonardo over USB.
2. Select **Tools → Board → Arduino Leonardo** and the Leonardo COM port.
3. Install the **MCP_CAN** library by `coryjfowler` via **Sketch → Include Library → Manage Libraries…** (tested with 1.5.1).
4. Open `firmware/f10_leonardo/f10_leonardo.ino` and click **Upload**.

After uploading, Leonardo reboots and the COM port may disappear for a couple of seconds.

### CAN sniffer (see what is actually on the bus)

Flash `firmware/can_sniffer/can_sniffer.ino` instead of the main sketch (same wiring, same library), open Serial Monitor at 115200. Every CAN frame is printed as `time_ms  ID  DLC  data`, plus a once-per-second summary `# N frames/s, total ... | IDs: ...`. If it shows `0 frames/s`, nothing is transmitting on the bus. The sniffer sends no data frames but runs in normal mode and ACKs valid frames. Flash `f10_leonardo.ino` back when done.

## 2. Configure SimHub

Tested with SimHub 9.11.11.

1. Open SimHub → **Settings → Plugins** → enable **Custom serial devices**.
2. Open **Custom serial devices** → **Add new serial device**:
   - Serial port: Leonardo COM port (e.g. `COM9 — Arduino Leonardo`)
   - Baudrate: `115200`
   - Enable RTS, Enable DTR, Automatic reconnect: ON
3. In **Update messages**, click **EDIT**, enable **Use JavaScript / JSExt**, and paste the whole file `simhub/custom_serial_message.js`.
4. Set update frequency to **60 Hz** (30–60 Hz works; 60 Hz is smoother).
5. Save and connect — status should become **Connected**.

### Forza Horizon 5

1. In SimHub: **Games → Forza Horizon 5**, UDP port `1101`.
2. In FH5: **Settings → HUD and Gameplay → Data Out**:
   - Data Out: **On**
   - Data Out IP Address: `127.0.0.1`
   - Data Out IP Port: `1101`
3. Test while actually driving — Forza may not send telemetry in menus or while paused.

### ETS2 / ATS

SimHub detects ETS2/ATS automatically. Start SimHub, then the game.

## Troubleshooting

- **Cluster not lighting up:** check +12 V on pins 1, 2, 11; GND on 7, 8; CAN-H/L on 6/12; 8 MHz crystal.
- **Only the 90 °C temperature shows:** SimHub is not receiving game telemetry or is not connected to Leonardo. SimHub must not say "Waiting for data".
- **SimHub says "Waiting for data":** enable Data Out in the game, match IP/port with SimHub, check Windows Firewall.
- **COM port won't open:** close Arduino Serial Monitor, wait ~2 s after connecting (Leonardo resets when the port opens), enable Automatic reconnect.
- **Jerky tachometer:** use 60 Hz in SimHub and the latest sketch; you can lower `RPM_NEEDLE_EASING` (e.g. `0.05f`).
- **Tachometer stops at 6000 RPM:** change `6000` in `simhub/custom_serial_message.js` and in `f10_leonardo.ino` (`processJsonMessage` clamp).
- **Clock doesn't show time:** frame `0x39E` is experimental; disable `ENABLE_EXPERIMENTAL_CLOCK_FRAME` if needed.

## License

GPL-3.0. Based on [r00li/CarCluster](https://github.com/r00li/CarCluster), [JackieZ123430/CarCluster-F10-Enhanced](https://github.com/JackieZ123430/CarCluster-F10-Enhanced) and [coryjfowler/MCP_CAN_lib](https://github.com/coryjfowler/MCP_CAN_lib).

### BeamNG.drive and other SimHub games

In SimHub open the **BeamNG.drive** game configuration and run automatic configuration. With **SH Telemetry Mod** (recommended) the cluster gets low beam, high beam, fog lights, turn signals/hazards, handbrake, per-wheel TPMS (`wheel_isDeflated_*`), coolant/oil temperature, fuel, speed, RPM, gear, Auto Hold and overspeed warning (80 km/h fallback or manual `V<kmh>`). With **Outgauge + motionSim** (port 63392, no mod) everything above works except low beam/fog/TPMS (not carried by OutGauge). Damage (check engine), cruise control and trailer are not available in BeamNG. Other SimHub games get the generic basics (speed, RPM, gear, fuel, turn signals if exposed, handbrake, clock, Auto Hold, overspeed).

### Game compatibility

| Feature | ETS2 / ATS | BeamNG (SH Telemetry Mod) | BeamNG (OutGauge) | Forza Horizon 4/5 and others |
|---|---|---|---|---|
| Speed, RPM, gear, fuel, clock | yes | yes | yes | yes |
| Coolant / oil temperature | yes | yes | yes | if game exposes it |
| Turn signals, hazards, handbrake | yes | yes | yes | if game exposes them |
| Low / high beam / fog lights | yes | yes | high beam only | - |
| Auto Hold, overspeed warning | yes | yes | yes | yes |
| Yellow / red Check Engine | yes (damage 15% / 50%) | - | - | - |
| Cruise control (CC-ID 69), trailer (CC-ID 153) | yes | - | - | - |
| Per-wheel TPMS | manual (C139 etc.) | yes | - | - |
| Cluster language (Russian), brightness, drive mode | yes | - | - | - |

