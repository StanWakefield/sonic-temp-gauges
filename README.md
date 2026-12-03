# Sonic 1.4T temp gauges — ESP32-S3 CAN dash

> **⚠️ Disclaimer — use at your own risk.**
> This is a personal hobby project, not a commercial or GM-approved product. It is provided
> "as is", with no warranty of any kind. Interfacing with your vehicle's OBD-II port means
> connecting your own hardware to a live CAN bus: wiring mistakes can short 12V into the wrong
> pin, damage the vehicle's modules or the transceiver, blow fuses, or brick the ESP32. Active
> OBD polling adds traffic to a bus shared with safety-relevant modules — extremely unlikely to
> cause trouble, but nobody can promise it can't. Nothing here should be relied on for
> engine-critical monitoring, and you shouldn't trust any gauge (including this one) over the
> car's own warning lights. If you build and wire this, you do so entirely at your own risk,
> and you are responsible for verifying every connection (especially ground and CAN H/L
> polarity) before plugging in. Verify temps against a known-good scanner before driving with
> it. Not affiliated with or endorsed by General Motors, Chevrolet, or Waveshare.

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
- **Park mode:** after 2 minutes of CAN silence the dash deep-sleeps (backlight off, ~µA draw);
  the first CAN bit from a waking vehicle wakes it (EXT0 wake on the CANRX pad, cold boot ~2 s).
  Timeout via the `CAN_IDLE_S` compile-time define. A sleeping board disappears from `lsusb` —
  that's normal, not a dead board; `idf.py flash` still works (its reset boots the chip normally).
- **Tap-to-toggle CAN feed:** the three raw-CAN lines along the bottom can be hidden/shown by
  tapping anywhere on the screen; the choice persists across sleep/wake (NVS key `feedvis`).
  Touch needs `CONFIG_EXAMPLE_LCD_TOUCH_CONTROLLER_GT911 1` in `monitor/main/lvgl_port.h`
  (the vendor default of 0 leaves the GT911 uninitialised).

Build & flash:

```bash
source idfenv.sh
cd monitor && idf.py build && idf.py -p /dev/ttyACM0 flash
# bench demo sweep: FAKE_DASH=1 idf.py build
```
