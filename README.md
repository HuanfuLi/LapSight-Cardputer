# LapSight-Cardputer

Racing lap-timing companion firmware for the **M5Stack Cardputer-Adv** (K132-Adv) + **Cap LoRa868 / Cap LoRa-1262** GNSS module.

The Cardputer becomes a standalone track-side timing computer: it receives real GNSS fixes (10 Hz), runs an authoritative lap-timing engine (sectors, laps, live delta vs. best lap), logs to microSD, and streams telemetry to the LapSight phone app over BLE (Nordic UART Service).

> Experimental project. Not a production device. Use at your own risk; follow your local traffic and racing rules.

## Features

- **GNSS**: ATGM336H-6N (multi-constellation) at **10 Hz** — unlocked and persisted at boot via CASIC commands (`PCAS02,100` / `PCAS03` / `PCAS00`)
- **Authoritative timing engine**: start/finish and sector line crossing detection, lap and sector times, best-lap 64-bin reference matching, **live delta**, pause/resume, point-to-point and reverse courses
- **Keyboard-navigated UI** (240×135 landscape): RACE / GLANCE / CAPTURE / COURSE / SYS pages
- **GLANCE page**: state word + huge live delta only; background color semantics — green = ahead of best lap, red = behind, purple = new best lap just set, black = no live delta
- **SD logging**: track-marking CSV and timing logs with power-loss recovery index, chunked download over BLE
- **CourseBundle**: receive a versioned, CRC-checked course from the phone app and cache it atomically
- **BLE**: Nordic UART Service (`LapSight-Cardputer`), LS1 control frames (mark/timing commands, state snapshots, log transfer, course upload, page control)

## Hardware

| Part | Notes |
|---|---|
| M5Stack Cardputer-Adv (K132-Adv) | ESP32-S3FN8, 240×135 ST7789V2, 56-key keyboard, microSD, BMI270, ES8311 speaker, 1750 mAh |
| Cap LoRa868 (U201) or Cap LoRa-1262 (U214) | GNSS = ATGM336H-6N @ AT6668, UART 115200 8N1, ceramic antenna (the LoRa radio is unused and parked) |
| microSD card | SDHC ≤32 GB, FAT32, MBR (SDXC/exFAT not supported) |

GNSS wiring is fixed by the Cap connector: **Serial1, RX=G15, TX=G13, 115200 8N1** (official M5Stack example pins). The Cap's SX1262 shares the SD SPI bus; the firmware parks its NSS/RST pins before SD init and retries at lower clocks.

## Build & flash

Requires Arduino IDE 2.x (ESP32 core) or the bundled `arduino-cli`.

```powershell
# 1. Clone dependencies into lib_deps/ (M5Cardputer, M5Unified, M5GFX, TinyGPSPlus)
powershell -ExecutionPolicy Bypass -File cardputer_companion\fetch_libs.ps1

# 2. Compile (outputs to cardputer_companion\build\)
powershell -ExecutionPolicy Bypass -File cardputer_companion\compile.ps1
```

Flash over USB-C:

1. Power switch **OFF**
2. Hold the **G0** button
3. Plug in USB-C, release G0 (download mode)
4. `arduino-cli upload --fqbn "esp32:esp32:esp32s3:CDCOnBoot=cdc,USBMode=hwcdc,FlashSize=8M,PartitionScheme=default_8MB" --port COMx --input-dir cardputer_companion\build cardputer_companion`
5. Switch **ON** and unplug

First GNSS fix needs open sky (cold start can take minutes; hot start is ~1–2 s).

## Keyboard map

The Cardputer has no dedicated arrows/ESC: they live in the FN layer printed on the keys. The firmware also maps the bare keys directly (no text entry exists on this device).

| Key | Action |
|---|---|
| SPACE hold (1.2 s) | start/stop timing (with course) or track marking; stop while running |
| SPACE tap | pause/resume timing |
| ENTER | start timing (idle + course) |
| ESC / `` ` `` | stop current session |
| `;` (FN+`;`) | start timing (idle + course) |
| `.` (FN+`.`) | stop session |
| `,` (FN+`,`) / `/` (FN+`/`) | previous / next page |
| N / P | previous / next page |
| R / H / C / D / G | jump to RACE / CAPTURE / COURSE / SYS / GLANCE |

## BLE protocol (LS1 over NUS)

The firmware advertises as `LapSight-Cardputer` with the Nordic UART Service (`6E400001-B5A3-F393-E0A9-E50E24DCCA9E`). Text control frames use the `LS1,` prefix, newline framed, 20-byte notifications. Implemented commands: `STATE_REQUEST`, `MARK_START/STOP`, `MARK_LOG_META/READ`, `COURSE_BEGIN/DATA/COMMIT/CLEAR`, `TIMING_START/PAUSE/RESUME/STOP`, `TIMING_LOG_META/READ/ACK`, `DISPLAY_PAGE`. Outbound frames: ACK (`LS1,A`), errors (`LS1,E`), state snapshots (`LS1,S`), telemetry (`LS1,T`), log data (`LS1,L` / `LS1,R`), course progress (`LS1,U`). NMEA RMC/GGA are forwarded raw so the phone can decode fixes itself.

## Repository layout

```
cardputer_companion/           full firmware (recommended)
  sketch.ino                   single-file Arduino sketch
  compile.ps1 / fetch_libs.ps1 build helpers
cardputer_companion_starter/   bring-up milestone: peripheral diagnostics + GNSS + BLE advertising
docs/hardware_notes.md         verified hardware facts and bring-up findings
```

## License

MIT (see LICENSE). Third-party dependencies: M5Cardputer / M5Unified / M5GFX (MIT), TinyGPSPlus (LGPL-2.1), ESP32 Arduino core (LGPL-2.1).
