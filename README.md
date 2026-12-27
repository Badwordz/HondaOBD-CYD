<p align="center"><img src="docs/assets/banner.png" alt="HondaOBD Dash: OBD-II dashboard for the ESP32 Cheap Yellow Display" width="100%"></p>

# HondaOBD Dash

An OBD-II dashboard for the **2.8" Cheap Yellow Display (ESP32-2432S028)**. It connects straight to a Bluetooth ELM327 adapter, no phone needed, and shows live engine data in ten Honda-inspired gauge styles.

Built for a 1999 Honda Civic EJ9 (ISO 9141-2 / K-line). It uses standard OBD-II requests, so other cars should work too, but only the EJ9 has been tested. Shift points, tyre sizes, gear ratios and engine size are adjustable on the screen.

**[Open the web installer](https://badwordz.github.io/HondaOBD-CYD/)** and flash it from Chrome or Edge. There are two versions, one for each display chip.

## Which version do I need?

CYD boards that look the same can have a different display chip:

| Version | Typical board |
|---|---|
| **ILI9341** | the original CYD with one USB port, and some with two |
| **ST7789** | many boards with two USB ports (USB-C and micro-USB) |

Not sure? Try one. A white screen, or a picture that is mirrored, striped or looks like a negative, means you need the other one. Installing the wrong version does no harm.

## Screens

<p align="center">
  <img src="docs/assets/dash-s2000.png" width="32%" alt="S2000 style"> <img src="docs/assets/dash-ek9.png" width="32%" alt="EK9 style"> <img src="docs/assets/dash-fl5.png" width="32%" alt="FL5 style">
  <img src="docs/assets/dash-crx.png" width="32%" alt="CRX digital style"> <img src="docs/assets/dash-hrv.png" width="32%" alt="HR-V style"> <img src="docs/assets/dash-nsx.png" width="32%" alt="NSX style">
  <img src="docs/assets/dash-ej9.png" width="32%" alt="EJ9 style"> <img src="docs/assets/dash-dc2.png" width="32%" alt="DC2 style"> <img src="docs/assets/dash-fd2.png" width="32%" alt="FD2 style">
  <img src="docs/assets/page-replay.png" width="32%" alt="Trip replay"> <img src="docs/assets/page-freeze.png" width="32%" alt="Freeze frame"> <img src="docs/assets/page-settings.png" width="32%" alt="Settings">
</p>

Rendered with the firmware's own drawing code and sample data, not photos.

## Features

- Ten dashboards with smooth needles, shift light, gear indicator and cold-engine warning
- Fault codes (read and clear), freeze frame and readiness tests
- Sprint times (0-100, 80-120, 100-200 km/h), 60 ft / 201 m / 402 m runs and a virtual dyno
- Fuel use, fuel trims and O2 sensor, estimated from manifold pressure when there is no air-mass sensor
- Battery and cranking test, trip computer, maintenance reminders
- Trip log on SD card (CSV) with replay on the screen
- Automatic dimming, screensaver and deep sleep that checks whether the engine runs
- Remembers two adapters, for use in two cars
- English and Dutch

Times, power, fuel use and distances are estimates calculated from OBD data.

## Hardware

- ESP32-2432S028 "Cheap Yellow Display", 2.8", with resistive touch
- Bluetooth ELM327 adapter. Classic Bluetooth is the main mode, BLE is available as an option and less tested
- 5 V supply, for example a USB car charger
- Optional: microSD card, FAT32. The firmware never formats a card

## First start

1. **Calibrate the touch panel**: hold the screen while the CYD boots and tap the three crosses.
2. Plug in the adapter and switch the ignition on. The dash searches for adapters with *CHX*, *OBD*, *ELM*, *CBT* or *V-LINK* in their name and remembers the one it connects to.
3. If pairing fails, open **Connection** and tap **PIN** to try 6789, 1234, 0000 or 1111. The CYD restarts and tries again.

The first connection can take up to a minute.

## Controls

| Where | Action |
|---|---|
| Any page | tap left or right half: previous / next page. Long press: back to the dashboard (some pages use it for reset or clear, shown at the bottom) |
| Dashboard | long press: next style |
| Settings | tap the header: change page. Bottom button: next group. Hold - or +: 10 steps. Hold the bottom button twice: defaults |
| Settings > Language | English or Dutch, restarts the dash |
| Info | long press: calibrate touch |
| Connection | PIN, SSP, unpair, scan, classic/BLE, rotate the picture 180° |

## Set it up for your car

In **Settings**: shift points and redline, engine displacement, tyre size (yours and stock), and gears. For the gears, drive at a steady speed in a gear, open the group and tap that gear's name to store the measured value.

## Build it yourself

1. Arduino IDE 2.x with **esp32 by Espressif Systems** 3.x (tested with 3.0.2) and the library **LovyanGFX** (tested with 1.3.2).
2. Board **ESP32 Dev Module**, partition scheme **Huge APP (3MB No OTA/1MB SPIFFS)**.
3. Open `HondaOBD_CYD/HondaOBD_CYD.ino`, set `TFT_PANEL` to `1` (ST7789) or `2` (ILI9341) and upload.

`tools/build.ps1` builds both versions for the web installer. The code comments are in Dutch.

Want your own picture in the screensaver? Put a `logo.h` next to the sketch with `HAS_LOGO 1`, `LOGO_W`, `LOGO_H` and an RGB565 array `logo_bitmap` (up to 300 x 175 pixels).

## Tests

`tests/run_tests.sh` compiles the real sketch and the real LovyanGFX code on a PC, connects it to a simulated ELM327 and runs under AddressSanitizer and UBSan. It covers pairing, fault codes, settings, language and sleep. It does not test the Bluetooth radio or timing on the chip.

## Troubleshooting

| Problem | Try |
|---|---|
| White, striped or mirrored picture | the other version (ILI9341 / ST7789) |
| Lines on an ILI9341 display | build with `ILI_SPI_HZ 27000000` |
| Touch reacts in the wrong place | calibrate the touch panel |
| Adapter not found | scan on the Connection page and check that no phone is connected to it. Some adapters are BLE only |
| "No ECU answer" | switch the ignition on. Not every car from before 2001 supports OBD-II |
| Card ignored | format it as FAT32 (exFAT and NTFS do not work) |

## Disclaimer

Unofficial project, not affiliated with or endorsed by Honda. Model names only describe the style of a dashboard. Use it at your own risk, do not operate it while driving, and use the sprint and dyno functions only where that is legal and safe.

Questions or ideas? Join the [Discord](https://discord.gg/crHrDhnBtG).

## License

[MIT](LICENSE). Uses [LovyanGFX](https://github.com/lovyan03/LovyanGFX) (FreeBSD license). The web installer bundles [ESP Web Tools](https://github.com/esphome/esp-web-tools) (Apache-2.0). `aafonts.h` is rendered from GNU FreeSans (GPLv3 with font exception).
