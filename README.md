<p align="center"><img src="docs/assets/banner.png" alt="HondaOBD Dash: OBD-II dashboard for the ESP32 Cheap Yellow Display" width="100%"></p>

# HondaOBD Dash

An OBD-II dashboard for the **2.8" Cheap Yellow Display (ESP32-2432S028)** and the **Hosyond 2.8" ESP32-S3 display** (LCDWIKI ES3C28P). It connects straight to an ELM327 adapter, no phone needed, and shows live engine data in ten Honda-inspired gauge styles.

Built for a 1999 Honda Civic EJ9 (ISO 9141-2 / K-line). It uses standard OBD-II requests, so other cars should work too, but only the EJ9 has been tested. Shift points, tyre sizes, gear ratios and engine size are adjustable on the screen, under **Settings**.

**[Open the web installer](https://badwordz.github.io/HondaOBD-CYD/)** and flash it from Chrome or Edge.

<p align="center"><img src="docs/assets/demo.gif" alt="Animated demo: six dashboards during a simulated drive" width="800"></p>
<p align="center"><sub>Simulated drive. The screens are rendered with the firmware's own drawing code, the interior, the road and the other cars are drawn.</sub></p>

> **No car at hand?** Try it at your desk with **[FakeOBD](https://github.com/Badwordz/FakeOBD)**, an ELM327 simulator for a second ESP32 or an M5Stack Atom Lite. See [Test it without a car](#test-it-without-a-car).

## Which version do I need?

The **Hosyond 2.8" ESP32-S3** has its own version. CYD boards that look the same can have a different display chip:

| Version | Typical board |
|---|---|
| **ILI9341** | the original CYD with one USB port, and some with two |
| **ST7789** | many boards with two USB ports (USB-C and micro-USB) |
| **Hosyond ESP32-S3** | Hosyond 2.8" ESP32-S3 / LCDWIKI ES3C28P, with speaker connector |

Not sure which CYD you have? Try one. A white screen, or a picture that is mirrored, striped or looks like a negative, means you need the other one. Installing the wrong version does no harm.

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
- Automatic dimming (CYD), screensaver and deep sleep that checks whether the engine runs
- Remembers two adapters, for use in two cars (CYD)
- Hosyond: a beep at your shift point, with adjustable volume and pitch
- Hosyond: finds BLE and Wi-Fi adapters by itself, nothing to set up
- English and Dutch

Times, power, fuel use and distances are estimates calculated from OBD data.

## Hardware

- ESP32-2432S028 "Cheap Yellow Display", 2.8", with resistive touch
- **or** Hosyond 2.8" ESP32-S3 (LCDWIKI ES3C28P, 16 MB flash, 8 MB PSRAM), with an optional small speaker
- An ELM327 adapter:

| Adapter | CYD | Hosyond ESP32-S3 |
|---|---|---|
| Classic Bluetooth | yes (main mode) | **no**, the ESP32-S3 has no classic Bluetooth |
| Bluetooth LE | yes, option on the Connection page | yes |
| Wi-Fi, open network with OBD, ELM327, V-LINK, VGATE, VEEPEAK or KONNWEI in its name | no | yes |

- 5 V supply, for example a USB car charger
- Optional: microSD card, FAT32. The firmware never formats a card

## First start

1. **CYD only, calibrate the touch panel**: hold the screen while the CYD boots and tap the three crosses.
2. Plug in the adapter and switch the ignition on. The dash searches for adapters with *CHX*, *OBD*, *ELM*, *CBT* or *V-LINK* in their name and remembers the one it connects to.
3. If pairing fails on a CYD, open **Connection** and tap **PIN** to try 6789, 1234, 0000 or 1111. The CYD restarts and tries again.

The first connection can take up to a minute.

## Test it without a car

[**FakeOBD**](https://github.com/Badwordz/FakeOBD) is a companion project. It turns an ESP32 DevKit or an M5Stack Atom Lite into an ELM327 adapter in a car that is always driving: moving gauges, gear changes, battery voltage and a stored fault code (P0133). This dashboard is developed and tested with it.

1. Flash a second board with the **[FakeOBD web flasher](https://badwordz.github.io/FakeOBD/)** and power it.
2. Start the dash. It finds FakeOBD by itself:

   | Dash | Connects to |
   |---|---|
   | CYD | `OBDII` over classic Bluetooth, PIN 1234 |
   | Hosyond ESP32-S3 | `OBDBLE` over Bluetooth LE, or the open Wi-Fi network `WiFi_OBDII` |

3. Watch the gauges move, open **Fault codes** to read and clear P0133, or wait for the sprint to see the shift light.

Turn FakeOBD off before you use the dash in your car, so that it connects to your real adapter. If you like FakeOBD, a star on [its repository](https://github.com/Badwordz/FakeOBD) helps others find it.

## Controls

| Where | Action |
|---|---|
| Any page | tap left or right half: previous / next page. Long press: back to the dashboard (some pages use it for reset or clear, shown at the bottom) |
| Dashboard | long press: next style |
| Settings | tap a group in the menu to open it. At the bottom: back to the menu, or on to the next group. Hold - or +: 10 steps. Hold a bottom button twice: everything back to defaults. Tap the header: change page |
| Settings > Language | English or Dutch, restarts the dash |
| Settings > Sound | Hosyond: shift beep on/off, volume and pitch (plays the beep when you change it) |
| Info | CYD: long press to calibrate touch |
| Connection | CYD: PIN, SSP, unpair, scan, classic/BLE, rotate the picture 180°. Hosyond: scan, search via Auto / BLE / Wi-Fi, rotate |

## Set it up for your car

Open **Settings** and tap:

| Group | What to set |
|---|---|
| **Shift points** | rpm for the shift light and beep, per gear |
| **Warnings** | start of the redline, temperature and battery limits |
| **Engine & fuel** | engine size, fuel price and tank size |
| **Tyres** | your tyre size and the stock size; the header shows how much the speed is corrected |
| **Gear ratios** | km/h per 1000 rpm for each gear. Drive at a steady speed in a gear, then tap the name of that gear to store the measured value |

## Build it yourself

Arduino IDE 2.x with **esp32 by Espressif Systems** 3.x and the library **LovyanGFX**. Use the right core version:

| Version | esp32 core | LovyanGFX |
|---|---|---|
| CYD | **3.0.2**. Core 3.3.12 also compiles, but leaves only 30 KB of free memory instead of 58 KB, which is too tight | 1.3.3 |
| Hosyond | 3.3.12 | 1.3.3 |

**CYD**

1. Board **ESP32 Dev Module**, partition scheme **Huge APP (3MB No OTA/1MB SPIFFS)**.
2. Open `HondaOBD_CYD/HondaOBD_CYD.ino`, set `TFT_PANEL` to `1` (ST7789) or `2` (ILI9341) and upload.

**Hosyond 2.8" ESP32-S3**: board **ESP32S3 Dev Module**, *USB CDC On Boot: Enabled*, *PSRAM: OPI PSRAM*, *Flash Size: 16MB*, partition scheme *16M Flash (3MB APP/9.9MB FATFS)*. The sketch recognizes the board by itself:

```
arduino-cli compile --fqbn "esp32:esp32:esp32s3:CDCOnBoot=cdc,PSRAM=opi,FlashSize=16M,PartitionScheme=app3M_fat9M_16MB" HondaOBD_CYD
```

`tools/build.ps1` builds all versions for the web installer. The code comments are in Dutch.

Want your own picture in the screensaver? Put a `logo.h` next to the sketch with `HAS_LOGO 1`, `LOGO_W`, `LOGO_H` and an RGB565 array `logo_bitmap` (up to 300 x 175 pixels).

## Automated tests

`tests/run_tests.sh` compiles the real sketch and the real LovyanGFX code on a PC, connects it to a simulated ELM327 and runs under AddressSanitizer and UBSan. It covers pairing, fault codes, settings, language and sleep, and for the Hosyond the Wi-Fi search, protocol search, shift beep and cached dials. It does not test the Bluetooth radio or timing on the chip; for that there is [FakeOBD](#test-it-without-a-car).

## Troubleshooting

| Problem | Try |
|---|---|
| White, striped or mirrored picture | the other version (ILI9341 / ST7789) |
| Lines on an ILI9341 display | build with `ILI_SPI_HZ 27000000` |
| Touch reacts in the wrong place | calibrate the touch panel |
| Adapter not found (Hosyond) | the adapter has to be BLE or Wi-Fi. A Wi-Fi adapter with a password is not supported |
| Adapter not found | scan on the Connection page and check that no phone is connected to it. Some adapters are BLE only |
| "No ECU answer" | switch the ignition on. Not every car from before 2001 supports OBD-II |
| Card ignored | format it as FAT32 (exFAT and NTFS do not work) |

## Disclaimer

Unofficial project, not affiliated with or endorsed by Honda. Model names only describe the style of a dashboard. Use it at your own risk, do not operate it while driving, and use the sprint and dyno functions only where that is legal and safe.

Questions or ideas? Join the [Discord](https://discord.gg/crHrDhnBtG).

## License

[MIT](LICENSE). Uses [LovyanGFX](https://github.com/lovyan03/LovyanGFX) (FreeBSD license). The web installer bundles [ESP Web Tools](https://github.com/esphome/esp-web-tools) (Apache-2.0). `aafonts.h` is rendered from GNU FreeSans (GPLv3 with font exception).
