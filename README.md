# Sonic 1.4T gauge + TPMS dash — ESP32-S3 CAN dash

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

The display is laid out as **COOLANT | BOOST | OIL TEMP | INTAKE + TPMS**. Intake is shown
as large text rather than a ladder, with a compact four-corner tire-pressure display below it.

Polls the vehicle in TWAI normal mode, one request per 250 ms round-robin. Engine requests go
to `0x7E0`; the ECM currently answers on `0x7E8`, while the firmware accepts the normal
`0x7E6..0x7EF` response range. TPMS requests go to the BCM at `0x241`, with replies on `0x641`.

| gauge | request | decode | refresh |
|---|---|---|---|
| COOLANT | `01 05` to `0x7E0` | A−40 °C → °F ladder 160–280 (220 mid; yellow ≥223, red ≥231) | 5 s |
| BOOST | `01 0B` to `0x7E0` | (MAP−101.3)/6.895 psi ladder −20…+30 | 250 ms |
| OIL TEMP | `22 11 54` to `0x7E0` | A−40 °C → °F ladder 150–320 (235 mid; yellow ≥245, red ≥250) | 5 s |
| INTAKE | `01 0F` to `0x7E0` | A−40 °C → large °F text display | 5 s |
| TPMS | `22 50 05..08` to `0x241` | BCM raw pressure / 16 kPa → PSI; FL, FR, RR, RL | 2 s poll cycle |

The TPMS DIDs were confirmed live in the car on 2026-12-19. The wheel mapping assumes the
OBDb Sonic parameter-card order: `5005` = front left, `5006` = front right, `5007` = rear
right, `5008` = rear left.

- `monitor/` — firmware (from the vendor LVGL demo; `main/main.c` is the whole app)
- `monitor/sdkconfig.defaults` — canonical config (PERF_MONITOR off, CAN GPIOs 15/16)
- `fonts/` — DSEG7 classic font + lv_font_conv generator commands
- `README-STATUS.md` — full build/debug log incl. the car wiring gotchas
  (ground to the **non-isolated** GND terminal, bounded RX drain, 0x7E8 replies)
- `idfenv.sh` — sources the IDF env on the dev box
- **Park mode:** after 2 minutes without fresh engine/OBD replies, the dash deep-sleeps
  (backlight off, ~µA draw); TPMS-only replies deliberately do not keep it awake. The first
  CAN bit from a waking vehicle wakes it (EXT0 wake on the CANRX pad, cold boot ~2 s).
  Timeout via the `CAN_IDLE_S` compile-time define. A sleeping board disappears from `lsusb` —
  that's normal, not a dead board; `idf.py flash` still works (its reset boots the chip normally).
- **CONNECTED indicator:** a small cyan label after the SONIC 1.4T title appears only while
  OBD2 replies are fresh (< 4 s). No replies = key off / not plugged in = hidden. The old
  3-line raw-CAN feed strip and its tap-to-toggle have been removed.

## Car power wiring

The dash runs from 5 V USB-C. Two feed options:

- **Cigarette lighter (via USB adapter):** simplest; outlet may be ignition-switched, so the
  board loses power at key-off (firmware sleep never gets a chance, but nothing drains either).
- **OBD2 port (permanent):** DLC **pin 16 = battery +12 V (always live, even parked)**,
  **pin 4 (or 5) = chassis ground**. Never feed 12 V into USB-C — cut the cable of a USB
  lighter adapter and splice red→pin 16, black→pin 4, keeping the adapter body as the
  12→5 V buck (or use an automotive 12→5 V buck module). CAN stays on DLC pins 6/14.

With an always-live feed, power management is the firmware's job: the park-mode deep sleep
above keeps parked draw near-µA once engine/OBD traffic stops and the vehicle's network times
out (unlocking or opening a door wakes the bus and the dash with it, and the dash re-sleeps
~2 min after OBD traffic stops). Acceptance test after wiring permanent power: lock the
car, wait 5 minutes, measure current in line — expect well under 5 mA. If the dash stays
awake, something on the bus is still producing engine/OBD responses.

## Build & flash

```bash
source idfenv.sh
cd monitor && idf.py build && idf.py -p /dev/ttyACM0 flash
# bench demo sweep: FAKE_DASH=1 idf.py build
```
