# Panasonic AC controller for Arduino Nano 33 IoT

A port of [DomiStyle/esphome-panasonic-ac](https://github.com/DomiStyle/esphome-panasonic-ac) to the Arduino Nano 33 IoT, with **both** Panasonic AC protocols supported:

- **DNSK-P11** via the **CN-WLAN** connector (newer units, handshake-based)
- **CZ-TACG1** via the **CN-CNT** connector (polling-based, exposes eco/econavi/mild_dry/power consumption)

Bridges to Home Assistant via MQTT with auto-discovery. No cloud, no Comfort Cloud account, all local.

The wire-level protocol code — handshakes, framing, checksums, polling, packet decoding — is a faithful port of the upstream ESPHome component. Only the framework glue (ESPHome climate/select/switch + Python config) is replaced with plain Arduino + WiFiNINA + ArduinoMqttClient + a custom HA Discovery bridge.

## Quick start

```bash
git clone https://github.com/<you>/panasonic-ac-nano33iot
cd panasonic-ac-nano33iot/PanasonicAC_Nano33IoT
cp secrets.h.template secrets.h
# edit secrets.h with your WiFi + MQTT credentials
# edit config.h to pick USE_PROTOCOL_WLAN or USE_PROTOCOL_CNT
```

Open `PanasonicAC_Nano33IoT.ino` in Arduino IDE, select **Arduino Nano 33 IoT** as the board, install the two libraries listed below, hit Upload.

## Picking the right protocol

Your AC determines this, not you. Check which connectors are on your AC's mainboard:

| Port | Protocol | Original module | Notes |
|---|---|---|---|
| **CN-WLAN** | DNSK-P11 | Panasonic DNSK-P11 (built-in Wi-Fi adapter) | Newer units. Handshake-based protocol. |
| **CN-CNT** | CZ-TACG1 | Panasonic CZ-TACG1 (external USB-style adapter) | Older + many newer units. Polling protocol with more features. |

Many units have both connectors. If yours does, prefer **CN-CNT** — it exposes eco, econavi, mild-dry, and current power consumption, which DNSK-P11 doesn't.

Set the chosen protocol in `PanasonicAC_Nano33IoT/config.h`:

```cpp
#define USE_PROTOCOL_WLAN
// #define USE_PROTOCOL_CNT
```

(Uncomment exactly one. Compile will error out otherwise.)

## Hardware

| Item | Notes |
|---|---|
| Arduino Nano 33 IoT | SAMD21 + NINA-W102. ~50 KB flash, ~12 KB SRAM with both protocols enabled. |
| Bi-directional level shifter, ≥2 channels | **Mandatory.** Nano 33 IoT GPIOs are 3.3V, not 5V-tolerant. AC UART is 5V. |
| Connector matching CN-WLAN or CN-CNT | DNSK-P11 cable harness or matching JST |
| Jumper wires, heatshrink, optional 3D-printed enclosure | |

⚠️ **Safety:** Disconnect mains before opening the AC. The mainboard has exposed 230V contacts. Neither I nor DomiStyle accept responsibility for damage to your AC or yourself.

## Wiring

```
   AC connector          Level shifter            Nano 33 IoT
   ------------          -------------            -----------
   5V             ---->  HV
   GND            ---->  GND (HV side)
                         GND (LV side)   <----    GND
   AC TX (DATA→ESP) -->  HV1   |   LV1   ---->    D0 (RX1)
   AC RX (ESP→DATA) <--  HV2   |   LV2   <----    D1 (TX1)
                         LV reference    <----    3V3
   5V (optional power)                  ---->     VIN (powers Nano from AC)
```

RX/TX directions are from the **Nano's** point of view. AC TX (data leaving the AC) goes to Nano D0 (RX1). Swap these and you'll see endless "Resending previous packet" in the serial log.

See `docs/wiring_*.md` for connector pinouts (TODO if needed).

## Libraries

Install via Arduino IDE → Tools → Manage Libraries:

- **WiFiNINA** (Arduino), ≥1.8.13
- **ArduinoMqttClient** (Arduino), ≥0.1.8

Also run **Tools → WiFiNINA Firmware Updater** once if the NINA firmware is old. Firmware ≥1.4.5 recommended.

## MQTT / Home Assistant

After flashing, the Nano connects to Wi-Fi, then to the MQTT broker. It publishes Home Assistant Discovery messages under `homeassistant/...` and state under `panasonic_ac/<DEVICE_ID>/...`. HA picks it up automatically.

Entities created:

| Entity | Always | CN-CNT only |
|---|:-:|:-:|
| `climate.<device_id>` | ✓ | |
| `sensor.<...>_outside_temperature` | ✓ | |
| `switch.<...>_nanoex` | ✓ | |
| `select.<...>_vertical_swing` | ✓ | |
| `select.<...>_horizontal_swing` | ✓ | |
| `switch.<...>_eco` | | ✓ |
| `switch.<...>_econavi` | | ✓ |
| `switch.<...>_mild_dry` | | ✓ |
| `sensor.<...>_power_consumption` | | ✓ |

`eco` / `econavi` / `mild_dry` are upstream-stubbed for DNSK-P11 (the original ESPHome component has TODO comments instead of implementations) so they're omitted from the CN-WLAN build.

## MQTT topic reference

All prefixed with `panasonic_ac/<DEVICE_ID>/`:

| Topic | Direction | Payload |
|---|---|---|
| `status` | RO (LWT) | `online` / `offline` |
| `mode/{set,state}` | RW | `off`, `heat_cool`, `cool`, `heat`, `dry`, `fan_only` |
| `temperature/{set,state}` | RW | float 16.0–30.0, 0.5°C steps |
| `current_temperature/state` | RO | float |
| `outside_temperature/state` | RO | float |
| `fan_mode/{set,state}` | RW | `Automatic`, `1`–`5` |
| `preset_mode/{set,state}` | RW | `Normal`, `Powerful`, `Quiet` |
| `swing_mode/{set,state}` | RW | `off`, `both`, `vertical`, `horizontal` |
| `vertical_swing/{set,state}` | RW | `up`/`up_center`/`center`/`down_center`/`down` (+ `swing`/`auto` on CN-CNT) |
| `horizontal_swing/{set,state}` | RW | `left`/`left_center`/`center`/`right_center`/`right` (+ `auto` on CN-CNT) |
| `nanoex/{set,state}` | RW | `ON` / `OFF` |
| `eco/{set,state}` | RW (CN-CNT) | `ON` / `OFF` |
| `econavi/{set,state}` | RW (CN-CNT) | `ON` / `OFF` |
| `mild_dry/{set,state}` | RW (CN-CNT) | `ON` / `OFF` |
| `power_consumption/state` | RO (CN-CNT) | watts |
| `action/state` | RO | `off`/`idle`/`cooling`/`heating`/`drying`/`fan` |

## Bring-up

Open Serial Monitor at 115200 baud:

**CN-WLAN expected output:**
```
Panasonic AC driver v2.5.0-nano33iot - DNSK-P11 (CN-WLAN)
[wifi] OK  IP=192.168.1.42
[mqtt] connected
[I] Using DNSK-P11 protocol via CN-WLAN
[D] Starting handshake [1/16]
[D] HS [2/16]
...
[I] DNSK-P11 protocol ready
```

**CN-CNT expected output:**
```
Panasonic AC driver v2.5.0-nano33iot - CZ-TACG1 (CN-CNT)
[wifi] OK
[mqtt] connected
[I] Using CZ-TACG1 protocol via CN-CNT
[V] Polling AC
[V] TX: 70 0A 00 00 00 00 00 00 00 00 00 00 7C
[V] RX: 70 0A 04 ...
[I] CZ-TACG1 protocol ready
```

Troubleshooting:

| Symptom | Cause |
|---|---|
| Endless "Resending previous packet" (WLAN) | AC silent. TX/RX swapped, no level shifter LV reference, missing GND, or wrong connector. |
| "Dropping invalid packet (checksum)" repeats | Bit errors on UART. Bad ground, long cable, level shifter rise time. |
| "Dropping invalid packet (length)" repeats (CNT) | Garbage on RX line. Usually TX/RX wiring. |
| `[mqtt] connect failed, code=5` | MQTT auth wrong. Code 5 = NOT_AUTHORIZED. Check user/pass in secrets.h. |
| `code=-2` | Can't reach broker. Wrong IP, firewall, or wrong subnet. |
| HA doesn't see the device | MQTT integration not enabled in HA, or discovery prefix isn't `homeassistant`. |

## What I deliberately dropped from upstream

- **ESPHome OTA / API / web server** — replaced by nothing. Add `ArduinoOTA` if you want OTA.
- **CN-WLAN `eco_switch`, `econavi_switch`, `mild_dry_switch`** — upstream is stubbed (`return; // TODO`). Not exposed in CN-WLAN builds.
- **`current_temperature_sensor`** (using an external sensor instead of the AC's reading) — not implemented; let me know if you need it.

## Repo layout

```
.
├── LICENSE
├── README.md
├── .gitignore
└── PanasonicAC_Nano33IoT/         <- Arduino sketch folder
    ├── PanasonicAC_Nano33IoT.ino
    ├── config.h                   <- pick protocol + identity
    ├── secrets.h.template         <- copy to secrets.h, fill in
    ├── PanasonicTypes.h           <- shared types + IDriver interface
    ├── PanasonicWLAN.h
    ├── PanasonicWLAN.cpp          <- CN-WLAN protocol port
    ├── PanasonicCNT.h
    ├── PanasonicCNT.cpp           <- CN-CNT protocol port
    ├── MqttBridge.h
    └── MqttBridge.cpp             <- HA discovery + topic plumbing
```

## Credits

- [DomiStyle/esphome-panasonic-ac](https://github.com/DomiStyle/esphome-panasonic-ac) — the protocol reverse-engineering and the original ESPHome implementation that this port is based on.
- Hardware drop-in replacement designs: [espthings.io](https://espthings.io) and [ingeniousmakers.com](https://ingeniousmakers.com).

## License

MIT. See [LICENSE](LICENSE). Original (C) DomiStyle.
