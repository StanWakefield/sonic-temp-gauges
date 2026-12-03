# ESP32-S3 Sonic 4-gauge dash — status (2026-12-01)

## CAN-wake deep sleep (added 2026-12-03, bench-verified)
- After `CAN_IDLE_S` (default 120 s) with zero RX frames: backlight off (CH422G output latches),
  TWAI uninstall (releases pads), `esp_sleep_enable_ext0_wakeup(CANRX pad, 0)`, deep sleep.
  Transceiver RXD idles HIGH; first dominant bus bit pulls it low -> wake = cold boot (no resume logic).
- Evidence: kernel log showed the USB-Serial-JTAG device DISCONNECT at idle+120 s (deep sleep
  kills USB) and re-enumerate 5 min later (EXT0 fired). Bench wake came from FLOATING
  unterminated CAN terminals drifting dominant — benign; a terminated in-car bus idles recessive.
- GPIO16 is RTC-capable on the S3 (EXT0 legal). Wake cause logged at boot.

## Hardware
- Waveshare ESP32-S3-Touch-LCD-4.3B (BOX): 800x480 RGB LCD, GT911 touch, CH422G expander, onboard CAN transceiver
- USB: Espressif ESP32-S3 USB JTAG/serial → `/dev/ttyACM0` (group dialout)
- Console: USB-Serial-JTAG (no boot-log buffering for late-opening sniffers; silence = no crash-loop)

## Toolchain (all working)
- ESP-IDF v5.3.4 at `/home/hermes/esp/esp-idf`; env helper: `source /home/hermes/esp32-can/idfenv.sh`
- Python: hermes portable python 3.14 venv `.espressif/python_env/idf5.3_py3.14_env`
- IDF installer skipped cmake/ninja → installed via `tools/idf_tools.py install cmake ninja`

## Firmware: `/home/hermes/esp32-can/monitor`
- From vendor demo `08_lvgl_Porting` (LVGL 8.3 vendored in `components/`, RGB+GT911 init via
  `waveshare_esp32_s3_rgb_lcd_init()`, which internally calls `lvgl_port_init(panel,tp)`)
- `main/main.c` = OEM ice-blue 4-gauge layout (sampled palette from user's dash photo):
  COOLANT / BOOST / INTAKE / OIL TEMP columns @ x-centres 100/300/500/700, DSEG7 **64px**
  7-seg values (generated, `fonts/`, 72px was too wide for 200px columns), °F units
  (BOOST = signed psi from MAP), amber placeholders on no-signal, header pills, divider rules,
  3-row hex feed, POLL/LISTEN badge, fr/errP status.
- **OBD polling ACTIVE**: `OBD_POLL=1` in `main/CMakeLists.txt` flips `waveshare_twai_port.c` to
  TWAI_MODE_NORMAL and enables round-robin requests to **0x7E0**, one per 250 ms:
  | gauge | request | decode |
  |---|---|---|
  | COOLANT | `02 01 05` | A−40 °C |
  | BOOST   | `02 01 0B` | (MAP−101.3)/6.895 psi |
  | INTAKE  | `02 01 0F` | A−40 °C |
  | OIL     | `03 22 11 54` (= Torque 221154) | A−40 °C, from `62 11 54` reply |
  PIDs validated against OBDb Sonic parameter cards (EOT 221154 A−40 confirmed vs real 2016 Sonic).
  Comment out the `target_compile_definitions(... OBD_POLL=1)` line for passive listen-only.
- TWAI on **GPIO15 (CANTX) / GPIO16 (CANRX)** @500 kbps — the BOX's onboard transceiver wiring
  (Waveshare wiki pin table). Kconfig defaults 0/2 are generic-sample values and are **LCD data
  pins** on this board — talking to itself: phantom lone-ACK then BUS-OFF, frames_rx=0 forever.
  Bus-off now auto-recovers (`TWAI_ALERT_BUS_OFF|BUS_RECOVERED` + `twai_initiate_recovery()`).
  GM alt timing: 836 kbps exists on some GMLAN — if errP floods on the car, swap
  `TWAI_TIMING_CONFIG_500KBITS()` in the port.
- **Bounded RX drain** (`drained++ < 8` on the receive loop): on the live car bus (~2000 fps
  HS-CAN traffic) an unbounded `while(twai_receive)` never yields and silently starves the
  OBD polling at the loop tail. Never remove the bound.
- `FAKE_DASH=1 idf.py build` enables the bench demo sweep (env-gated CMake → `FAKE_TEMP`).
  Default build = real CAN only.
- CRITICAL: any LVGL object/timer creation from non-LVGL tasks needs
  `lvgl_port_lock(-1)/unlock`; `lv_obj_set_style_text_color` needs the selector arg (3 args).
- Build+flash: `idf.py build && idf.py -p /dev/ttyACM0 flash`
- Fonts regen: `cd fonts && npx lv_font_conv --font DSEG7-Classic/DSEG7Classic-Bold.ttf --size 64
  --bpp 4 --symbols "0123456789:.°-" --format lvgl --lv-font-name lv_font_dseg7_64 -o ...` then
  `sed 's|lvgl/lvgl.h|lvgl.h|'` and copy into `main/` + add to CMakeLists SRCS.

## Verification status
- Vendor LVGL widgets demo: user confirmed playing on screen ✓
- OEM-style single coolant build: camera-verified ✓ (superseded by 4-gauge build)
- 4-gauge °F build on bench: serial `sonic-dash up`, TWAI driver installed;
  **poller proven**: throttled `poll tx #1/#21/#41 fail: ESP_ERR_TIMEOUT` ≈ 4 req/s round-robin
  (floating bench bus never ACKs — expected; `221154` goes out 1/s). Screen camera-verified:
  4 headers + 7-seg values + units + dividers ✓; right-column margin fixed via 64px font.
- Failed flash once left board hung (USB gone) → user pressed RST. If screen dark + no ttyACM0: ask for RST.
- Coolant TEMP = stacked-bar ladder (12 rungs, bottom-up), range 120–240°F, rungs go
  COL_RED above 221°F. User confirmed on bench display ✓ (2026-12-01). Note: the webcam
  desaturates small red segments to white in photos — an entire 'red never renders' hunt
  was a capture artifact; FB readback + user eyes are the ground truth for hue.
- BOOST = same stacked-bar ladder style, range −20..+30 psi (all cyan, no red threshold),
  "%d PSI" readout under ladder; MAP-derived on live CAN. Camera-verified 2-rung layout
  (ladder+ladder+digits+digits) ✓.
- ALL FOUR gauges are ladders now (INTAKE 60–160°F, OIL 120–240°F red>250 — my defaults).
  Refresh split: only BOOST repaints every 250 ms tick; COOLANT + INTAKE + OIL every 5 s
  (20×250 ms divider). Camera-verified: three slow columns plateau-step, BOOST live-tracks.

## Camera loop (webcam-capture skill)
- Full frame + blue-blob cell-scan to re-find screen bbox (board moves!): latest glass bbox
  ~(640,480)-(1120,760) at 1920x1080; crop ~510x300 @ (630,465), scale 2x, vision_analyze.
- Exposure `camctrl /dev/video0 exposure auto 0`; manual value ~120 for dark LVGL UI.

## Car session 2015 Sonic 1.4T — LIVE (2026-12-02)
- Wiring: pin 6→CAN H, pin 14→CAN L, **pins 4+5→ board 6-36V-section GND** (NOT the isolated-IO
  GND — isolation barrier left common-mode floating: lone-ACK-then-bus-off). Power via laptop USB
  (board flashed/monitored remotely over SSH to `stanw@192.168.68.81`, COM4, key `~/.ssh/laptop_re`).
- Debug trail (all wire-verified over COM4): GPIO0/2→15/16 (transceiver pairing), DLC ground to
  non-isolated GND, RX-drain bound restored polling. ECM answers on **0x7E8** (accept 0x7E6-0x7EF).
- Proof capture (key-on, engine cold): `03 41 05 3B` ECT 19°C, `03 41 0F 43` IAT 27°C,
  `03 41 0B 64` MAP 100 kPa, `04 62 11 54 3D` EOT 21°C — all PIDs answering, `poll tx ok` sustained.
- Remote ops notes: orphaned python processes from timed-out SSH keep COM4 locked
  (`PermissionError`, silent reads) — `tasklist /FI "IMAGENAME eq python.exe"` then kill by PID;
  after repeated port churn the board console can wedge → 5 s USB unplug fixes.
- Debug build 2026-12-03: serial diagnostics stripped (BUS: report, poll tx logs, RX id hex) and
  UI de-cluttered per user: bottom-right fr/errP counter removed, footer now just "SONIC 1.4T".
  Bus-off auto-recovery warning log kept. Camera-verified on glass ✓.
  The bottom-right FPS/CPU widget was LVGL's sysmon: `CONFIG_LV_USE_PERF_MONITOR=y` came from
  sdkconfig.defaults (vendor demo) — now =n there and in sdkconfig; verified empty bottom-right.
  Defaults also fixed to the real CAN GPIOs (EXAMPLE_TX/RX_GPIO_NUM 15/16) so a clean reconfigure
  can't silently revert to the dead 0/2 pairing.

## Next
1. ~~Confirm gauge values live on screen~~ — user confirmed working in car (2026-12-02).
   Still to watch: warm-up climb and boost response under throttle (not yet observed running).
2. Optional: Sonic-specific boost DID `22 20E3` (16-bit, kPa/100) vs MAP-derived.
3. Move board power to pin-16 buck harness for permanent install; strip debug logging for release.
