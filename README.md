# Multi Shutter

Trigger the **stock camera app** on multiple phones from one board — no app to install.

The board acts as a BLE HID keyboard and sends **Volume Up** (HID consumer usage `0x00E9`), which iOS and Android stock cameras use as the shutter button. Each board can hold up to **8 phones** at once. Multiple boards synchronise over **ESP-NOW**, so pressing one button fires every board (and every connected phone).

<img src="images/sticks3.jpg" alt="M5StickS3 running Multi Shutter" width="280">

## Supported devices

| Board | Chip | Max phones |
|---|---|---|
| M5StickS3 | ESP32-S3 | 8 |
| Arduino Nesso N1 | ESP32-C6 | 8 |

Phones: iOS devices (stock Camera app), Android devices whose stock camera supports volume-key shutter.

## Build & flash

Requirements: [PlatformIO Core **6.2.0 or newer**](https://docs.platformio.org/) (do not use `6.2.0.post1`), USB cable.

```bash
# M5StickS3
pio run -e sticks3 -t upload

# Arduino Nesso N1
pio run -e nesso -t upload
```

Notes:

- The first build downloads the pioarduino platform and compiles ESP-IDF from source (long).
- PlatformIO `6.2.0.post1` rejects the pioarduino platform; use 6.2.0 or newer.
- Nesso uses USB CDC for `Serial`; M5StickS3 uses UART. Do not swap the flags between the two environments.
- Nesso factory-new board: build and flash the merged factory image at `0x0`
  (`pio run -e nesso -t upload` does this).

## Pair and shoot

1. Power on the board — it advertises as **KB-S3** (or KB-N1 / KB-N2 / KB-N3).
2. Pair it from the phone's Bluetooth settings.
3. Open the stock camera, then:
   - **A (short press)** — photo
   - **B (short press)** — start/stop video
4. Up to 8 phones per board.

## Multiple boards

Build the same source with a different `BOARD_ROLE` (`N1`, `N2`, `N3`, …). The BLE name becomes `KB-<role>`. Boards on the same 2.4 GHz channel share status and relay every trigger over ESP-NOW; press any board's button and all connected phones shoot together.

```ini
-DBOARD_ROLE="\"N1\""
```

## Limitations

- The ESP32 controller has a fixed number of connection/activity slots. Once **8 phones are connected**, advertising stops and no additional phone can be paired until one disconnects.

## Third-party components

- [NimBLE-Arduino](https://github.com/h2zero/NimBLE-Arduino) — Apache-2.0, vendored in `lib/` with two small patches (see `lib/NimBLE-Arduino/PATCHES.md`).
- [M5Unified](https://github.com/m5stack/M5Unified) — MIT, pulled by PlatformIO.
- [pioarduino platform-espressif32](https://github.com/pioarduino/platform-espressif32) — build platform.

## License

Apache-2.0. See [LICENSE](LICENSE).
