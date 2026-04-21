# esphome-fl1DoorLrStudy

ESPHome firmware for the first-floor door sensor between the living room and study. Runs on an [Olimex ESP32-POE](https://www.olimex.com/Products/IoT/ESP32/ESP32-POE/open-source-hardware) (ESP32, Ethernet, PoE) and integrates with Home Assistant via the ESPHome native API.

## Hardware

| Component | Part | Interface | Notes |
|-----------|------|-----------|-------|
| MCU | Olimex ESP32-POE (rev 3.0) | — | Powered via PoE |
| I/O expander | PCF8574 | I2C 0x20 | GPIO extension for door/relay/touch |
| ToF distance sensor | VL53L1X | I2C 0x29 | People counting, SDA=GPIO13 SCL=GPIO16 |
| Light sensor | BH1750 | I2C 0x23 | Illuminance, 30 s interval |
| Magnetic door lock | Relay via PCF8574 pin 2 | PCF8574 | Controls electromagnetic lock |
| Door contact (RID) | Reed switch via PCF8574 pin 3 | PCF8574 | Detects door open/closed |
| Touch sensor (living room wall) | TTP223 via PCF8574 pin 1 | PCF8574 | Opens study door from living room side |
| Touch sensor (study wall) | TTP223 via PCF8574 pin 0 | PCF8574 | Opens study door from study side |

## Features

- **People counting** — VL53L1X ToF sensor + custom Roode algorithm counts entries and exits through the doorway; publishes `People Count` number entity to HA.
- **Presence detection** — binary sensor goes true while someone is in either ToF zone; debounced 500 ms.
- **Door control** — relay opens/closes the magnetic lock; door contact sensor triggers lock state automatically.
- **Conditional touch activation** — living-room touch sensor only opens the door when the `Enter Study from LivingRoom enable` switch is on.
- **Illuminance** — BH1750 light sensor, useful for automation based on ambient light.
- **OTA rollback protection** — `esp_ota_mark_app_valid_cancel_rollback()` called at boot priority 900 so a bad firmware is rolled back automatically.

## Custom Components

All three components live in `components/` and are loaded as `external_components` with `type: local`.

### `vl53l1x`

ESP-IDF native driver for the ST VL53L1X time-of-flight sensor. Replaces the Arduino-based upstream component.

Key features:
- Model ID verification before init (rejects non-VL53L1X devices at 0x29)
- Non-blocking ranging via a two-phase state machine (start → data-ready check → read)
- Optional interrupt pin support with I2C-poll fallback
- Configurable ranging modes: `Shortest` / `Short` / `Medium` / `Long` / `Longer` / `Longest` (or `auto`)
- Offset and crosstalk calibration values

### `roode`

People-counting algorithm on top of `vl53l1x`. Uses two ROI zones (entry / exit) to determine direction of travel.

Key features:
- Sliding-window minimum distance for robust zone detection
- Auto ranging-mode selection based on measured idle distances
- Calibration runs at boot and can be triggered at runtime via the `Recalibrate` button
- `invert` flag to swap entry/exit direction
- `orientation` support (`parallel` / `perpendicular` to sensor mounting)
- Publishes: entry/exit zone distances, thresholds, ROI dimensions, version, last direction event

### `persisted_number`

Helper component for a number entity whose value survives reboots.

## Using in Your Own Project

Add to your ESPHome YAML to import `vl53l1x` and `roode` directly from this repo:

```yaml
external_components:
  - source:
      type: git
      url: https://github.com/fireto/esphome-fl1DoorLrStudy
      ref: main
    components: [vl53l1x, roode]
```

Pin to a specific release tag for stability (e.g. `ref: v1.0.0`). Use `ref: main` to always track the latest.

Minimal people-counter config:

```yaml
i2c:
  sda: GPIO21
  scl: GPIO22

vl53l1x:
  calibration:
    ranging: auto

roode:
  sampling: 2
  roi: auto
  detection_thresholds:
    min: 30%
    max: 85%

number:
  - platform: roode
    people_counter:
      name: People Count

binary_sensor:
  - platform: roode
    presence_sensor:
      name: Presence

text_sensor:
  - platform: roode
    entry_exit_event:
      name: Last Direction
```

## YAML Configuration

```
fl1DoorLrStudy.yml       — main config (substitutions, packages, component config)
common/
  ethernet.yml           — Olimex PoE Ethernet
  api.yml                — ESPHome native API (HA integration)
  ota.yml                — OTA updates
  logger.yml             — log level (DEBUG by default)
  time.yml               — SNTP time sync
  webserver.yml          — Web server v3
```

## Build & Flash

ESPHome is run via Podman (not Docker or the direct CLI):

```bash
# Compile
podman run --rm -v "$PWD":/config:z -w /config --network host \
  ghcr.io/esphome/esphome:latest compile fl1DoorLrStudy.yml

# OTA upload (device must be reachable on the network)
podman run --rm -v "$PWD":/config:z -w /config --network host \
  ghcr.io/esphome/esphome:latest upload fl1DoorLrStudy.yml

# USB flash (CH340 on /dev/ttyUSB0 — use when OTA is unavailable)
podman run --rm -v "$PWD":/config:z -w /config --privileged \
  -v /dev/ttyUSB0:/dev/ttyUSB0 \
  ghcr.io/esphome/esphome:latest upload --device /dev/ttyUSB0 fl1DoorLrStudy.yml

# Stream logs
podman run --rm -v "$PWD":/config:z -w /config --network host \
  ghcr.io/esphome/esphome:latest logs fl1DoorLrStudy.yml
```

## Flashing Notes

The device runs ESP-IDF with OTA rollback enabled. If the device fails to call `esp_ota_mark_app_valid_cancel_rollback()` within the boot window (e.g. 10 crashes in 60 s trigger ESPHome safe mode), it rolls back to the previous firmware automatically. Use USB flash to recover from a state where OTA is unavailable.
