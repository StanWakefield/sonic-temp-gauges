# Sonic 1.4T temp gauges — ESP32-S3 CAN dash

Four-gauge climate-style dash for a 2015 Sonic 1.4T on a
[Waveshare ESP32-S3-Touch-LCD-4.3B (BOX)](https://www.waveshare.com/wiki/ESP32-S3-Touch-LCD-4.3B)
(800x480 RGB LCD, ESP-IDF 5.3 + LVGL 8.4, onboard CAN transceiver on **GPIO15/16**).

Polls the engine via OBD-II (DLC pins 6/14) in TWAI normal mode, one request per 250 ms
round-robin; the ECM answers on `0x7E8`:

| gauge | request | decode | refresh |
|---|---|---|---|
| COOLANT | `01 05` | A−40 °C → °F ladder 120–240, red >221 | 5 s |
| BOOST | `01 0B` | (MAP−101.3)/6.895 psi ladder −20…+30 | 250 ms |
| INTAKE | `01 0F` | A−40 °C → °F ladder 60–160 | 5 s |
| OIL | `22 11 54` (GMLAN DID) | A−40 °C → °F ladder 120–240, red >250 | 5 s |

- `monitor/` — firmware (from the vendor LVGL demo; `main/main.c` is the whole app)
- `monitor/sdkconfig.defaults` — canonical config (PERF_MONITOR off, CAN GPIOs 15/16)
- `fonts/` — DSEG7 classic font + lv_font_conv generator commands
- `README-STATUS.md` — full build/debug log incl. the car wiring gotchas
  (ground to the **non-isolated** GND terminal, bounded RX drain, 0x7E8 replies)
- `idfenv.sh` — sources the IDF env on the dev box

Build & flash:

```bash
source idfenv.sh
cd monitor && idf.py build && idf.py -p /dev/ttyACM0 flash
# bench demo sweep: FAKE_DASH=1 idf.py build
```
