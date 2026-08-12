# Hardware notes

Verified facts and bring-up findings for the Cardputer-Adv + Cap GNSS companion (2026-08).

## Verified hardware facts

| Item | Fact | Source |
|---|---|---|
| Cardputer-Adv (K132-Adv) | Stamp-S3A = ESP32-S3FN8, 8 MB flash, **no PSRAM**, 240×135 ST7789V2, 56-key keyboard (TCA8418 on G8/G9), microSD (CS=G12 MOSI=G14 SCK=G40 MISO=G39), BMI270, ES8311 + 1 W speaker, 1750 mAh | docs.m5stack.com/en/core/Cardputer-Adv |
| Cap GNSS | ATGM336H-6N @ AT6668; UART 115200 8N1; GPS/QZSS/BD2/BD3/GAL/GLO; B1I+B1C, L1, E1, R1; 50 ch; <1.5 m CEP50; **max 10 Hz** | docs.m5stack.com/en/cap/Cap_LoRa868 |
| GNSS pins | Serial1 RX=G15 TX=G13, 115200 (official example) | docs.m5stack.com/en/arduino/projects/cap/cap_lora868 |
| 10 Hz config | CASIC protocol: `$PCAS02,100` = 10 Hz, `$PCAS03` per-sentence rates, `$PCAS00` persists to module flash | CASIC receiver protocol spec R6 |

## Bring-up findings

- **Display orientation**: M5GFX auto-detect configures this panel as 135×240 with rotation 1 as the board default, producing the 240×135 landscape canvas that matches the visible screen. Forcing rotation 0 renders 90° off.
- **SD card**: ESP32 SD library does not support SDXC/exFAT. Use SDHC ≤32 GB, FAT32, MBR. A 1 GB SDHC card mounted at 25 MHz.
- **LoRa coexistence**: the Cap's SX1262 shares the SD SPI bus (G40/G14/G39). Park its NSS (G5)/RST (G3) high and leave IRQ/BUSY as inputs before SD init; SD init retries at 25 MHz → 4 MHz → 400 kHz.
- **NMEA quality**: indoor = 0 satellites with valid checksums (link healthy); outdoor FIX with `ck_fail=0`; ~600 B/s at 1 Hz.
- **First fix**: cold start needs open sky and can take minutes (per M5Stack docs); hot start ~1.4 s (module keeps ephemeris).
- **10 Hz unlock measured**: unique PVT epochs counted via RMC sentence arrivals (UTC hhmmss granularity collapses sub-second fixes); firmware reports `pvt_rate` per second. Measured 10 Hz on device and in the phone app.
- **Keyboard FN layer**: arrows/ESC are FN combos printed on `;` `,` `.` `/` and `` ` `` keys; firmware also maps the bare keys since there is no text entry.
- **USB-C serial stall**: with no host reading, `Serial.printf` over USB CDC can block the whole loop. The firmware sets `Serial.setTxTimeoutMs(0)` to keep writes non-blocking.
