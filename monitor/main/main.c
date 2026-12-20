/* CAN dash for 2015 Sonic 1.4T, styled after the OEM ice-blue cluster
 * Gauges: COOLANT (01 05) / BOOST (01 0B MAP-derived) / OIL (22 1154) / INTAKE (01 0F)
 * TPMS: BCM DIDs 5005/5006/5007/5008 via 0x241 -> 0x641, car-verified.
 * All temps in Fahrenheit. Core PIDs verified against Sonic OBDb parameter cards
 * (EOT 22 1154 = A-40 C confirmed against a real 2016 Sonic response).
 * Waveshare ESP32-S3-Touch-LCD-4.3B (800x480 RGB). TWAI GPIO15/16 @ 500 kbps
 * (onboard transceiver; CANRX doubles as EXT0 deep-sleep wake line).
 * Deep-sleeps after CAN_IDLE_S of no engine/OBD replies; first dominant bit wakes the S3.
 * OBD_POLL=1 (CMakeLists) -> TWAI normal mode + request polling; =0 -> listen-only.
 */
#include <stdio.h>
#include <string.h>
#include <math.h>
#include <inttypes.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "esp_log.h"
#include "esp_sleep.h"
#include "driver/usb_serial_jtag.h"
#include "nvs_flash.h"
#include "esp_timer.h"
#include "driver/twai.h"

#include "lvgl.h"
#include "lvgl_port.h"
#include "waveshare_rgb_lcd_port.h"
#include "waveshare_twai_port.h"

LV_FONT_DECLARE(lv_font_dseg7_64)

static const char *DASH_TAG = "sonic-dash";

/* Park-mode power: after CAN_IDLE_S with no decoded OBD/engine reply, backlight
 * off + deep sleep. Do NOT key this on arbitrary CAN RX frames: in a parked,
 * locked Sonic other modules can keep HS-CAN traffic alive for a long time,
 * which used to keep the display on forever while the CONNECTED indicator was
 * already off. EXT0 wake on the CANRX pad going LOW = first dominant bus bit. */
#ifndef CAN_IDLE_S
#define CAN_IDLE_S 120
#endif
#ifndef USB_HOST_HOLD_S
#define USB_HOST_HOLD_S 30
#endif
#define CAN_RX_WAKE_GPIO ((gpio_num_t)CONFIG_EXAMPLE_RX_GPIO_NUM)

/* Bench visual-test mode: animate all four gauges without a car. Set 0 for the car. */
#ifndef FAKE_TEMP
#define FAKE_TEMP 0   /* demo sweep; set via `FAKE_DASH=1` env at build (CMakeLists) */
#endif

/* OEM-cluster palette (sampled from user's dash photo) */
#define COL_BLUE_DARK   0x06102E
#define COL_BLUE_BASE   0x0E2160
#define COL_CYAN        0x79E6FF
#define COL_CYAN_DIM    0x2F7FB0
#define COL_CYAN_BOX    0x17365E
#define COL_LINE        0x3F7FBE
#define COL_WARN        0xFFB347   /* no-signal amber */
#define COL_RED         0xFF3B3B   /* hot-limit threshold */
#define COL_YELLOW      0xFFD800   /* caution threshold */

/* gauge ranges + color thresholds (deg F, inclusive triggers) */
#define COOL_MIN_F 160
#define COOL_MAX_F 280             /* 220 F at mid-scale */
#define COOL_YEL_F 223
#define COOL_RED_F 231
#define OIL_MIN_F  150
#define OIL_MAX_F  320             /* 235 F at mid-scale */
#define OIL_YEL_F  245
#define OIL_RED_F  250
#define OBD_STALE_US 4000000       /* no OBD reply for 4 s -> CONNECTED hidden */

/* GM BCM stores learned direct-TPMS pressures as proprietary UDS DIDs.
 * OBDb parameter cards for Sonic list these as 16-bit / 16 kPa values. */
#define TPMS_CAN_REQ_ID    0x241
#define TPMS_CAN_REPLY_ID  0x641
#define TPMS_STALE_US      180000000  /* 3 min without a BCM pressure sample */
#define ARRAY_COUNT(a) ((uint16_t)(sizeof(a) / sizeof((a)[0])))

enum {
    TPMS_FL = 0,
    TPMS_FR = 1,
    TPMS_RL = 2,
    TPMS_RR = 3,
    TPMS_COUNT = 4,
};

/* ---------- shared state ---------- */
typedef struct {
    uint32_t frames_total;
    uint32_t err_passive;
    int16_t  coolant_c;
    int16_t  iat_c;
    int16_t  eot_c;
    uint16_t map_kpa;
    bool     v_ect, v_iat, v_eot, v_map;
    int16_t  tpms_psi[TPMS_COUNT];
    int64_t  tpms_last_us[TPMS_COUNT];
    int64_t  last_obd_us;          /* timestamp of last decoded OBD/engine reply */
    char     feed[6][48];
    int      feed_head;
} can_state_t;

static can_state_t g_can;
static SemaphoreHandle_t g_can_lock;

static void can_lock(void)   { xSemaphoreTake(g_can_lock, portMAX_DELAY); }
static void can_unlock(void) { xSemaphoreGive(g_can_lock); }

static inline int c2f_i(int c) { return (c * 9) / 5 + 32; }

static int tpms_idx_for_did(uint8_t did)
{
    switch (did) {
        case 0x05: return TPMS_FL;
        case 0x06: return TPMS_FR;
        case 0x07: return TPMS_RR;  /* OBDb Sonic order: FL, FR, RR, RL */
        case 0x08: return TPMS_RL;
        default:   return -1;
    }
}

/* ---------- OBD decode (ISO-TP single frames; GM replies on 0x7E7, ISO on 0x7E8..0x7EF) ---------- */
static void decode_frame(twai_message_t *m)
{
    uint32_t id = m->identifier;
    if (m->extd || m->rtr) return;

    const bool engine_reply = (id >= 0x7E6 && id <= 0x7EF && m->data_length_code >= 4);
    const bool tpms_reply   = (id == TPMS_CAN_REPLY_ID && m->data_length_code >= 6);
    if (!engine_reply && !tpms_reply) return;

    uint8_t pci = m->data[0];
    if ((pci & 0xF0) != 0x00) return;                 /* single frame only */
    uint8_t mode = m->data[1];

    can_lock();

    if (engine_reply && mode == 0x41) {
        uint8_t pid = m->data[2];
        if (pid == 0x05) { g_can.coolant_c = (int16_t)m->data[3] - 40; g_can.v_ect = true; }
        if (pid == 0x0F) { g_can.iat_c    = (int16_t)m->data[3] - 40; g_can.v_iat = true; }
        if (pid == 0x0B) { g_can.map_kpa  = m->data[3];               g_can.v_map = true; }
        if (pid == 0x05 || pid == 0x0F || pid == 0x0B) g_can.last_obd_us = esp_timer_get_time();
    } else if (engine_reply && mode == 0x62 && m->data[2] == 0x11 && m->data[3] == 0x54
               && m->data_length_code >= 5) {
        g_can.eot_c = (int16_t)m->data[4] - 40;       /* GM 22 1154 EOT: A-40 C */
        g_can.v_eot = true;
        g_can.last_obd_us = esp_timer_get_time();
    }

    if (tpms_reply && mode == 0x62 && m->data[2] == 0x50) {
        int idx = tpms_idx_for_did(m->data[3]);
        if (idx >= 0) {
            uint16_t raw = ((uint16_t)m->data[4] << 8) | m->data[5];
            int kpa_x16 = raw;                        /* raw / 16 kPa */
            int psi = (int)roundf((float)kpa_x16 * 0.0090648586f);
            g_can.tpms_psi[idx] = (int16_t)psi;
            g_can.tpms_last_us[idx] = esp_timer_get_time();
        }
    }

    can_unlock();
}

/* ---------- diagnostic request polling (active only when OBD_POLL defined) ---------- */
static const struct {
    uint32_t can_id;
    uint8_t data[4];
} diag_reqs[] = {
    { 0x7E0, { 0x02, 0x01, 0x05, 0xCC } },   /* ECT */
    { 0x7E0, { 0x02, 0x01, 0x0B, 0xCC } },   /* MAP */
    { 0x7E0, { 0x02, 0x01, 0x0F, 0xCC } },   /* IAT */
    { 0x7E0, { 0x03, 0x22, 0x11, 0x54 } },   /* GM enhanced EOT */

    /* GM BCM TPMS DIDs: FL, FR, RR, RL. These are read-only 22 service reads. */
    { TPMS_CAN_REQ_ID, { 0x03, 0x22, 0x50, 0x05 } },
    { TPMS_CAN_REQ_ID, { 0x03, 0x22, 0x50, 0x06 } },
    { TPMS_CAN_REQ_ID, { 0x03, 0x22, 0x50, 0x07 } },
    { TPMS_CAN_REQ_ID, { 0x03, 0x22, 0x50, 0x08 } },
};
#define N_DIAG_REQS (int)(sizeof(diag_reqs) / sizeof(diag_reqs[0]))
static bool s_log_first_tx = true;
static volatile int s_tx_ok = 0;

static void poll_diag_req(int idx)
{
    twai_message_t tx = {0};
    tx.identifier = diag_reqs[idx].can_id;
    tx.data_length_code = 8;
    memcpy(tx.data, diag_reqs[idx].data, 4);
    memset(tx.data + 4, 0xCC, 4);
    if (twai_transmit(&tx, pdMS_TO_TICKS(50)) == ESP_OK) {
        if (s_log_first_tx) {
            ESP_LOGI(DASH_TAG, "first diag poll: 0x%03X seq=%d", (unsigned)tx.identifier, idx);
            s_log_first_tx = false;
        }
        s_tx_ok++;
    }
}

/* ---------- TWAI receive + poll task ---------- */
static void can_rx_task(void *arg)
{
    twai_message_t m;
    int req_i = 0;
    int64_t boot_us = esp_timer_get_time();
    for (;;) {
        uint32_t alerts = 0;
        twai_read_alerts(&alerts, pdMS_TO_TICKS(250));
        if (alerts & TWAI_ALERT_ERR_PASS) { can_lock(); g_can.err_passive++; can_unlock(); }
        if (alerts & TWAI_ALERT_BUS_OFF) {
            ESP_LOGW(DASH_TAG, "BUS-OFF: initiating recovery");
            twai_initiate_recovery();
        }
        if (alerts & TWAI_ALERT_BUS_RECOVERED)
            ESP_LOGI(DASH_TAG, "bus recovered, back on");

        int drained = 0;
        while (drained++ < 8 && twai_receive(&m, pdMS_TO_TICKS(10)) == ESP_OK) {
            can_lock();
            g_can.frames_total++;
            can_unlock();
            decode_frame(&m);
        }

#ifdef OBD_POLL
        poll_diag_req(req_i);
        req_i = (req_i + 1) % N_DIAG_REQS;
#endif

#if !FAKE_TEMP
        int64_t power_ref_us;
        can_lock();
        power_ref_us = g_can.last_obd_us;
        can_unlock();
        if (power_ref_us == 0) power_ref_us = boot_us;

        /* When plugged into a PC/dev host, the ESP32-S3 USB Serial/JTAG peripheral
         * receives SOF packets. Treat that as "bench/USB power" and keep the dash
         * awake so development work doesn't have to wake the board repeatedly.
         * SOF detection can flap briefly depending on host/console state, so latch
         * the suppression for a hold window after the last USB-host sighting. */
        bool usb_host_now = usb_serial_jtag_is_connected();
        static int64_t last_usb_host_us = 0;
        static bool usb_sleep_blocked_prev = false;
        const int64_t now_us = esp_timer_get_time();
        if (usb_host_now) last_usb_host_us = now_us;

        bool usb_sleep_blocked = (last_usb_host_us != 0 &&
                                  now_us - last_usb_host_us < (int64_t)USB_HOST_HOLD_S * 1000000);
        if (usb_sleep_blocked != usb_sleep_blocked_prev) {
            usb_sleep_blocked_prev = usb_sleep_blocked;
            ESP_LOGI(DASH_TAG, "USB host %s: idle deep sleep %s",
                     usb_sleep_blocked ? "detected/held" : "absent/expired",
                     usb_sleep_blocked ? "disabled" : "enabled");
        }

        if (!usb_sleep_blocked &&
            esp_timer_get_time() - power_ref_us > (int64_t)CAN_IDLE_S * 1000000) {
            ESP_LOGI(DASH_TAG, "no OBD reply %ds -> deep sleep (wakes on first CAN bit)", CAN_IDLE_S);
            wavesahre_rgb_lcd_bl_off();
            twai_stop();
            twai_driver_uninstall();   /* release RX pad for RTC EXT0 */
            vTaskDelay(pdMS_TO_TICKS(100));
            ESP_ERROR_CHECK(esp_sleep_enable_ext0_wakeup(CAN_RX_WAKE_GPIO, 0));
            esp_deep_sleep_start();
        }
#endif
    }
}

/* ---------- LVGL ---------- */
#define N_GAUGES 4
#define GAUGE_COOLANT 0
#define GAUGE_BOOST   1
#define GAUGE_OIL     2
#define GAUGE_INTAKE  3

#define LADDER_N 12                    /* stacked bars, per-gauge ranges:
                                          COOLANT 160..280 F (220 mid; yellow >=223, red >=231)
                                          BOOST  -20..+30 psi
                                          OIL    150..320 F (235 mid; yellow >=245, red >=250)
                                          INTAKE text-only + TPMS below */
#define BOOST_MIN_PSI (-20)
#define BOOST_MAX_PSI 30
#define IAT_MIN_F   60
#define IAT_MAX_F   160
static lv_obj_t *ladder[N_GAUGES][LADDER_N];
static const char *g_names[N_GAUGES] = {"COOLANT", "BOOST", "OIL TEMP", "INTAKE"};
static lv_obj_t *lbl_unit[N_GAUGES];
static const char *g_units[N_GAUGES] = {"\xC2\xB0" "F", "PSI", "\xC2\xB0" "F", "\xC2\xB0" "F"};
static lv_obj_t *lbl_iat_temp;
static lv_obj_t *lbl_tpms[TPMS_COUNT];
static lv_obj_t *lbl_conn;             /* "CONNECTED" — visible while OBD2 replies stream */

static void mk_title_label(lv_obj_t *parent, const char *txt, lv_coord_t cx, lv_coord_t y,
                           const lv_font_t *font, uint32_t color)
{
    lv_obj_t *l = lv_label_create(parent);
    lv_label_set_text(l, txt);
    lv_obj_set_style_text_font(l, font, 0);
    lv_obj_set_style_text_color(l, lv_color_hex(color), 0);
    lv_obj_set_style_bg_opa(l, LV_OPA_0, 0);
    lv_obj_set_style_border_width(l, 0, 0);
    lv_obj_set_style_outline_width(l, 0, 0);
    lv_obj_set_style_shadow_width(l, 0, 0);
    lv_obj_align(l, LV_ALIGN_TOP_MID, cx - 400, y);
}

static void mk_vline(lv_obj_t *parent, lv_coord_t x)
{
    lv_obj_t *l = lv_obj_create(parent);
    lv_obj_remove_style_all(l);
    lv_obj_set_size(l, 1, 380);
    lv_obj_set_style_bg_color(l, lv_color_hex(COL_LINE), 0);
    lv_obj_set_style_bg_opa(l, LV_OPA_COVER, 0);
    lv_obj_set_pos(l, x, 50);
}

static lv_obj_t *mk_tpms_label(lv_obj_t *parent, lv_coord_t x, lv_coord_t y)
{
    lv_obj_t *l = lv_label_create(parent);
    lv_label_set_text(l, "--");
    lv_obj_set_size(l, 54, LV_SIZE_CONTENT);
    lv_obj_set_style_text_font(l, &lv_font_montserrat_24, 0);
    lv_obj_set_style_text_color(l, lv_color_hex(COL_WARN), 0);
    lv_obj_set_style_text_align(l, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_set_style_bg_opa(l, LV_OPA_0, 0);
    lv_obj_set_style_border_width(l, 0, 0);
    lv_obj_set_style_outline_width(l, 0, 0);
    lv_obj_set_style_shadow_width(l, 0, 0);
    lv_obj_set_pos(l, x, y);
    return l;
}

static void build_tire_pressure_ui(lv_obj_t *scr)
{
    /* Intake column (x=700): INTAKE / temp / simplified tire-pressure car view. */
    mk_title_label(scr, "TIRE PSI", 700, 120, &lv_font_montserrat_16, COL_CYAN_DIM);

    /* Top-down hatchback silhouette traced from the reference icon: solid
       body with windshield / sunroof / side-window / rear-window glass as
       transparent cutouts (1-bit alpha, MSB-first rows), recolored to the
       panel line color via img_recolor. 80 x 160 px, ~1:2 like the icon. */
    const lv_coord_t TPMS_CAR_W = 80;
    const lv_coord_t TPMS_CAR_H = 160;
    static const uint8_t car_mask[] = {
        0x00, 0x00, 0x00, 0x00, 0x07, 0xE0, 0x00, 0x00, 0x00, 0x00,
        0x00, 0x00, 0x00, 0x7F, 0xFF, 0xFF, 0xFE, 0x00, 0x00, 0x00,
        0x00, 0x00, 0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0x00, 0x00, 0x00,
        0x00, 0x00, 0x03, 0xFF, 0xFF, 0xFF, 0xFF, 0xC0, 0x00, 0x00,
        0x00, 0x00, 0x1F, 0xFF, 0xFF, 0xFF, 0xFF, 0xF8, 0x00, 0x00,
        0x00, 0x00, 0x3F, 0xFF, 0xFF, 0xFF, 0xFF, 0xFC, 0x00, 0x00,
        0x00, 0x00, 0x4F, 0xFF, 0xFF, 0xFF, 0xFF, 0xF2, 0x00, 0x00,
        0x00, 0x01, 0x9F, 0xFF, 0xFF, 0xFF, 0xFF, 0xF9, 0x80, 0x00,
        0x00, 0x03, 0x7F, 0xFF, 0xFF, 0xFF, 0xFF, 0xFE, 0xC0, 0x00,
        0x00, 0x02, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x40, 0x00,
        0x00, 0x05, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xA0, 0x00,
        0x00, 0x03, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xC0, 0x00,
        0x00, 0x03, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xC0, 0x00,
        0x00, 0x07, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xE0, 0x00,
        0x00, 0x0F, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xF0, 0x00,
        0x00, 0x0F, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xF0, 0x00,
        0x00, 0x1F, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xF8, 0x00,
        0x00, 0x5F, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFA, 0x00,
        0x00, 0x7F, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFE, 0x00,
        0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x00,
        0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x00,
        0x01, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x80,
        0x01, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x80,
        0x01, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x80,
        0x01, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x80,
        0x01, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x80,
        0x01, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x80,
        0x01, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x80,
        0x01, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x80,
        0x01, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x80,
        0x01, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x80,
        0x01, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x80,
        0x01, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x80,
        0x01, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x80,
        0x01, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x80,
        0x01, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x80,
        0x01, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x80,
        0x01, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x80,
        0x01, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x80,
        0x01, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x80,
        0x01, 0xFF, 0xFF, 0xF0, 0x00, 0x00, 0x0F, 0xFF, 0xFF, 0x80,
        0x01, 0xFF, 0xFE, 0x00, 0x00, 0x00, 0x00, 0x7F, 0xFF, 0x80,
        0x01, 0xFF, 0xF0, 0x00, 0x00, 0x00, 0x00, 0x0F, 0xFF, 0x80,
        0x00, 0xFF, 0xC0, 0x00, 0x00, 0x00, 0x00, 0x03, 0xFF, 0x00,
        0x00, 0xFF, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xFF, 0x00,
        0x00, 0xFE, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x7F, 0x00,
        0x01, 0xFC, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x3F, 0x80,
        0x01, 0xFC, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x3F, 0x80,
        0x01, 0xFC, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x3F, 0x80,
        0x01, 0xFC, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x3F, 0x80,
        0x01, 0xFC, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x3F, 0x80,
        0x01, 0xFC, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x3F, 0x80,
        0x01, 0xFC, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x3F, 0x80,
        0x01, 0xFC, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x3F, 0x80,
        0x01, 0xFC, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x3F, 0x80,
        0x03, 0xFC, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x3F, 0xC0,
        0x0F, 0xFE, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x7F, 0xF0,
        0x1F, 0xFE, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x7F, 0xF8,
        0x3F, 0x9E, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x79, 0xFC,
        0x7F, 0x8E, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x71, 0xFE,
        0xFF, 0x8E, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x71, 0xFF,
        0xF1, 0x8E, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x71, 0x8F,
        0x01, 0x8F, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xF1, 0x80,
        0x01, 0x87, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xE1, 0x80,
        0x01, 0x87, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xE1, 0x80,
        0x01, 0x87, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xE1, 0x80,
        0x01, 0x87, 0x80, 0x00, 0x00, 0x00, 0x00, 0x01, 0xE1, 0x80,
        0x01, 0x87, 0x80, 0x3F, 0xFF, 0xFF, 0xFC, 0x01, 0xE1, 0x80,
        0x01, 0x87, 0xC7, 0xFF, 0xFF, 0xFF, 0xFF, 0xE3, 0xE1, 0x80,
        0x01, 0x87, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xE1, 0x80,
        0x01, 0x87, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xE1, 0x80,
        0x01, 0x83, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xC1, 0x80,
        0x01, 0x83, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xC1, 0x80,
        0x01, 0x83, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xC1, 0x80,
        0x01, 0x83, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xC1, 0x80,
        0x01, 0x83, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xC1, 0x80,
        0x01, 0x83, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xC1, 0x80,
        0x01, 0x83, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xC1, 0x80,
        0x01, 0x83, 0xFF, 0xE0, 0x00, 0x00, 0x07, 0xFF, 0xC1, 0x80,
        0x01, 0x81, 0xFF, 0x00, 0x00, 0x00, 0x00, 0xFF, 0x81, 0x80,
        0x01, 0x81, 0xFE, 0x00, 0x00, 0x00, 0x00, 0x7F, 0x81, 0x80,
        0x01, 0x81, 0xFE, 0x00, 0x00, 0x00, 0x00, 0x7F, 0x81, 0x80,
        0x01, 0xC1, 0xFC, 0x00, 0x00, 0x00, 0x00, 0x3F, 0x83, 0x80,
        0x01, 0xC1, 0xFC, 0x00, 0x00, 0x00, 0x00, 0x3F, 0x83, 0x80,
        0x01, 0xC1, 0xFC, 0x00, 0x00, 0x00, 0x00, 0x3F, 0x83, 0x80,
        0x01, 0xC1, 0xFC, 0x00, 0x00, 0x00, 0x00, 0x3F, 0x83, 0x80,
        0x01, 0xC1, 0xFC, 0x00, 0x00, 0x00, 0x00, 0x3F, 0x83, 0x80,
        0x01, 0xC1, 0xFC, 0x00, 0x00, 0x00, 0x00, 0x3F, 0x83, 0x80,
        0x01, 0xC0, 0xFC, 0x00, 0x00, 0x00, 0x00, 0x3F, 0x03, 0x80,
        0x01, 0xC0, 0xFC, 0x00, 0x00, 0x00, 0x00, 0x3F, 0x03, 0x80,
        0x01, 0xC0, 0xFC, 0x00, 0x00, 0x00, 0x00, 0x3F, 0x03, 0x80,
        0x01, 0xC0, 0xFC, 0x00, 0x00, 0x00, 0x00, 0x3F, 0x03, 0x80,
        0x01, 0xC0, 0xFC, 0x00, 0x00, 0x00, 0x00, 0x3F, 0x03, 0x80,
        0x01, 0xC0, 0xFC, 0x00, 0x00, 0x00, 0x00, 0x3F, 0x03, 0x80,
        0x01, 0xC0, 0xFE, 0x00, 0x00, 0x00, 0x00, 0x7F, 0x03, 0x80,
        0x01, 0xC0, 0xFE, 0x00, 0x00, 0x00, 0x00, 0x7F, 0x03, 0x80,
        0x01, 0xC0, 0xFF, 0x80, 0x00, 0x00, 0x01, 0xFF, 0x03, 0x80,
        0x01, 0xC0, 0xFF, 0xFE, 0x00, 0x00, 0x7F, 0xFF, 0x03, 0x80,
        0x01, 0xE0, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x07, 0x80,
        0x01, 0xE0, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x07, 0x80,
        0x01, 0xF0, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x0F, 0x80,
        0x01, 0xFD, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xBF, 0x80,
        0x01, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x80,
        0x01, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x80,
        0x01, 0xE3, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xC7, 0x80,
        0x01, 0xE1, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x87, 0x80,
        0x00, 0xE0, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x07, 0x00,
        0x00, 0xE0, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x07, 0x00,
        0x00, 0xE0, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x07, 0x00,
        0x00, 0xE0, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x07, 0x00,
        0x00, 0xE0, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x07, 0x00,
        0x00, 0xF0, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x0F, 0x00,
        0x00, 0xF0, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x0F, 0x00,
        0x00, 0xF0, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x0F, 0x00,
        0x00, 0xF0, 0x7F, 0xFF, 0xFF, 0xFF, 0xFF, 0xFE, 0x0F, 0x00,
        0x00, 0xF0, 0x7F, 0xFF, 0xFF, 0xFF, 0xFF, 0xFE, 0x0F, 0x00,
        0x00, 0xF0, 0x7F, 0xFF, 0xFF, 0xFF, 0xFF, 0xFE, 0x0F, 0x00,
        0x00, 0xF0, 0x7F, 0xFF, 0xFF, 0xFF, 0xFF, 0xFE, 0x0F, 0x00,
        0x00, 0xF0, 0x7F, 0xFF, 0xFF, 0xFF, 0xFF, 0xFE, 0x0F, 0x00,
        0x00, 0xF0, 0x7F, 0xFF, 0xFF, 0xFF, 0xFF, 0xFE, 0x0F, 0x00,
        0x00, 0xF8, 0x7F, 0xFF, 0xFF, 0xFF, 0xFF, 0xFE, 0x1F, 0x00,
        0x00, 0xF8, 0x7F, 0xFF, 0xFF, 0xFF, 0xFF, 0xFE, 0x1F, 0x00,
        0x00, 0xF8, 0x7F, 0xFF, 0xFF, 0xFF, 0xFF, 0xFE, 0x1F, 0x00,
        0x00, 0xF8, 0x7F, 0xFF, 0xFF, 0xFF, 0xFF, 0xFE, 0x1F, 0x00,
        0x00, 0xF8, 0x7F, 0xFF, 0xFF, 0xFF, 0xFF, 0xFE, 0x1F, 0x00,
        0x00, 0xF8, 0x7F, 0xFF, 0xFF, 0xFF, 0xFF, 0xFE, 0x1F, 0x00,
        0x00, 0xF8, 0x7F, 0xFF, 0xFF, 0xFF, 0xFF, 0xFE, 0x1F, 0x00,
        0x00, 0xFC, 0x7F, 0xFF, 0xFF, 0xFF, 0xFF, 0xFE, 0x3F, 0x00,
        0x00, 0xFC, 0x3F, 0xFF, 0xFF, 0xFF, 0xFF, 0xFC, 0x3F, 0x00,
        0x00, 0xFC, 0x3F, 0xFF, 0xFF, 0xFF, 0xFF, 0xFC, 0x3F, 0x00,
        0x00, 0xFC, 0x3F, 0xFF, 0xFF, 0xFF, 0xFF, 0xFC, 0x3F, 0x00,
        0x00, 0xFC, 0x3F, 0xFF, 0xFF, 0xFF, 0xFF, 0xFC, 0x3F, 0x00,
        0x00, 0xFC, 0x3F, 0xFF, 0xFF, 0xFF, 0xFF, 0xFC, 0x3F, 0x00,
        0x00, 0xFC, 0x3F, 0xFF, 0xFF, 0xFF, 0xFF, 0xFC, 0x3F, 0x00,
        0x00, 0xFC, 0x3F, 0xFF, 0xFF, 0xFF, 0xFF, 0xFC, 0x3F, 0x00,
        0x00, 0xFE, 0x3F, 0xFF, 0xFF, 0xFF, 0xFF, 0xFC, 0x7F, 0x00,
        0x00, 0xFE, 0x3F, 0xFF, 0xFF, 0xFF, 0xFF, 0xFC, 0x7F, 0x00,
        0x00, 0xFE, 0x7F, 0xFF, 0xFF, 0xFF, 0xFF, 0xFE, 0x7F, 0x00,
        0x00, 0xFE, 0x7F, 0xFF, 0xFF, 0xFF, 0xFF, 0xFE, 0x7F, 0x00,
        0x00, 0xFE, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x7F, 0x00,
        0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x00,
        0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x00,
        0x00, 0x7F, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFE, 0x00,
        0x00, 0x7F, 0xFF, 0x1F, 0xFF, 0xFF, 0xF8, 0xFF, 0xFE, 0x00,
        0x00, 0x3F, 0xFF, 0x81, 0xFF, 0xFF, 0x81, 0xFF, 0xFC, 0x00,
        0x00, 0x3F, 0xFF, 0xE0, 0x00, 0x00, 0x07, 0xFF, 0xFC, 0x00,
        0x00, 0x3F, 0xFD, 0xFF, 0xC0, 0x03, 0xFF, 0xBF, 0xFC, 0x00,
        0x00, 0x3F, 0xF8, 0x7F, 0xFF, 0xFF, 0xFE, 0x1F, 0xFC, 0x00,
        0x00, 0x3F, 0xF8, 0x3F, 0xFF, 0xFF, 0xFC, 0x1F, 0xFC, 0x00,
        0x00, 0x3F, 0xF8, 0x03, 0xFF, 0xFF, 0xC0, 0x1F, 0xFC, 0x00,
        0x00, 0x3F, 0xF0, 0x00, 0x00, 0x00, 0x00, 0x0F, 0xFC, 0x00,
        0x00, 0x3F, 0xF0, 0x00, 0x00, 0x00, 0x00, 0x0F, 0xFC, 0x00,
        0x00, 0x1F, 0xF0, 0x00, 0x00, 0x00, 0x00, 0x0F, 0xF8, 0x00,
        0x00, 0x1F, 0xF8, 0x00, 0x00, 0x00, 0x00, 0x1F, 0xF8, 0x00,
        0x00, 0x0F, 0xFC, 0x00, 0x00, 0x00, 0x00, 0x3F, 0xF0, 0x00,
        0x00, 0x03, 0xFF, 0x00, 0x00, 0x00, 0x00, 0xFF, 0xC0, 0x00,
        0x00, 0x00, 0xFF, 0xE0, 0x00, 0x00, 0x07, 0xFF, 0x00, 0x00,
        0x00, 0x00, 0x3F, 0xFF, 0xFF, 0xFF, 0xFF, 0xFC, 0x00, 0x00,
        0x00, 0x00, 0x03, 0xFF, 0xFF, 0xFF, 0xFF, 0xC0, 0x00, 0x00,
        0x00, 0x00, 0x00, 0x03, 0xFF, 0xFF, 0xC0, 0x00, 0x00, 0x00
    };

    const lv_coord_t car_x = 660;   /* centers the 80px body on column x=700 */
    const lv_coord_t car_y = 168;
    lv_obj_t *car = lv_canvas_create(scr);
    lv_canvas_set_buffer(car, (void *)car_mask, TPMS_CAR_W, TPMS_CAR_H, LV_IMG_CF_ALPHA_1BIT);
    lv_obj_set_style_img_recolor(car, lv_color_hex(COL_LINE), 0);
    lv_obj_set_style_img_recolor_opa(car, LV_OPA_COVER, 0);
    lv_obj_clear_flag(car, LV_OBJ_FLAG_CLICKABLE | LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_set_pos(car, car_x, car_y);

    lbl_tpms[TPMS_FL] = mk_tpms_label(scr, 601, 172);
    lbl_tpms[TPMS_FR] = mk_tpms_label(scr, 745, 172);
    lbl_tpms[TPMS_RL] = mk_tpms_label(scr, 601, 292);
    lbl_tpms[TPMS_RR] = mk_tpms_label(scr, 745, 292);
}

static void build_ui(void)
{
    lv_obj_t *scr = lv_scr_act();
    lv_obj_set_style_bg_color(scr, lv_color_hex(COL_BLUE_BASE), 0);
    lv_obj_set_style_bg_grad_color(scr, lv_color_hex(COL_BLUE_DARK), 0);
    lv_obj_set_style_bg_grad_dir(scr, LV_GRAD_DIR_VER, 0);

    /* 4 columns, centres at 100/300/500/700. Intake moved rightmost and becomes text-only. */
    static const lv_coord_t cols[N_GAUGES] = {100, 300, 500, 700};
    for (int i = 0; i < N_GAUGES; i++) {
        mk_title_label(scr, g_names[i], cols[i], 16, &lv_font_montserrat_20, COL_CYAN);

        if (i == GAUGE_INTAKE) {
            lbl_unit[i] = NULL;
            for (int k = 0; k < LADDER_N; k++) ladder[i][k] = NULL;

            lbl_iat_temp = lv_label_create(scr);
            lv_label_set_text(lbl_iat_temp, "--" "\xC2\xB0" "F");
            lv_obj_set_style_text_font(lbl_iat_temp, &lv_font_montserrat_48, 0);
            lv_obj_set_style_text_color(lbl_iat_temp, lv_color_hex(COL_WARN), 0);
            lv_obj_set_style_bg_opa(lbl_iat_temp, LV_OPA_0, 0);
            lv_obj_align(lbl_iat_temp, LV_ALIGN_TOP_MID, cols[i] - 400, 56);
        } else {
            /* stacked-bar ladder */
            lv_coord_t lad_h = 282, lad_w = 64, seg_gap = 6;
            lv_coord_t cell = (lad_h - (LADDER_N - 1) * seg_gap) / LADDER_N;
            lv_coord_t lad_y0 = 372;   /* bottom edge */
            for (int k = 0; k < LADDER_N; k++) {
                ladder[i][k] = lv_obj_create(scr);
                /* NOTE: do NOT call lv_obj_remove_style_all() here — on this LVGL 8.3
                   port, bg_color runtime updates on remove_style_all'd objects are
                   never repainted. Zero the visual parts explicitly instead. */
                lv_obj_set_style_border_width(ladder[i][k], 0, 0);
                lv_obj_set_style_shadow_width(ladder[i][k], 0, 0);
                lv_obj_set_style_outline_width(ladder[i][k], 0, 0);
                lv_obj_set_style_pad_all(ladder[i][k], 0, 0);
                lv_obj_set_scrollbar_mode(ladder[i][k], LV_SCROLLBAR_MODE_OFF);
                lv_obj_clear_flag(ladder[i][k], LV_OBJ_FLAG_SCROLLABLE);
                lv_obj_set_size(ladder[i][k], lad_w, cell);
                lv_obj_set_style_radius(ladder[i][k], 4, 0);
                lv_obj_set_style_bg_color(ladder[i][k], lv_color_hex(COL_CYAN), 0);
                lv_obj_set_style_bg_opa(ladder[i][k], LV_OPA_10, 0);
                lv_obj_set_pos(ladder[i][k], cols[i] - lad_w / 2, lad_y0 - (k + 1) * cell - k * seg_gap);
            }

            lbl_unit[i] = lv_label_create(scr);
            lv_label_set_text(lbl_unit[i], g_units[i]);
            lv_obj_set_style_text_font(lbl_unit[i], &lv_font_montserrat_24, 0);
            lv_obj_set_style_text_color(lbl_unit[i], lv_color_hex(COL_CYAN_DIM), 0);
            lv_obj_align(lbl_unit[i], LV_ALIGN_TOP_MID, cols[i] - 400, 380);
        }
    }

    build_tire_pressure_ui(scr);

    mk_vline(scr, 200);
    mk_vline(scr, 400);
    mk_vline(scr, 600);

    /* footer: SONIC 1.4T + CONNECTED (shown only while OBD2 replies stream) */
    lv_obj_t *foot = lv_label_create(scr);
    lv_label_set_text(foot, "SONIC 1.4T");
    lv_obj_set_style_text_font(foot, &lv_font_montserrat_16, 0);
    lv_obj_set_style_text_color(foot, lv_color_hex(COL_CYAN_BOX), 0);
    lv_obj_align(foot, LV_ALIGN_BOTTOM_LEFT, 16, -8);

    lbl_conn = lv_label_create(scr);
    lv_label_set_text(lbl_conn, "CONNECTED");
    lv_obj_set_style_text_font(lbl_conn, &lv_font_montserrat_16, 0);
    lv_obj_set_style_text_color(lbl_conn, lv_color_hex(COL_CYAN), 0);
    lv_obj_align_to(lbl_conn, foot, LV_ALIGN_OUT_RIGHT_MID, 12, 0);
    lv_obj_add_flag(lbl_conn, LV_OBJ_FLAG_HIDDEN);
}

static const int g_red_at[N_GAUGES] = { COOL_RED_F, 0x7FFFFFFF, OIL_RED_F, 0x7FFFFFFF };
static const int g_yel_at[N_GAUGES] = { COOL_YEL_F, 0x7FFFFFFF, OIL_YEL_F, 0x7FFFFFFF };

static void ladder_set(int i, int val, int vmin, int vmax, bool valid)
{
    const bool is_psi = (i == GAUGE_BOOST);
    if (!valid) {
        for (int k = 0; k < LADDER_N; k++)
            lv_obj_set_style_bg_opa(ladder[i][k], LV_OPA_10, 0);
        lv_label_set_text(lbl_unit[i], is_psi ? "-- PSI" : "--" "\xC2\xB0" "F");
        lv_obj_set_style_text_color(lbl_unit[i], lv_color_hex(COL_WARN), 0);
        return;
    }
    int steps = (val - vmin) * LADDER_N / (vmax - vmin);
    if (steps < 0) steps = 0;
    if (steps > LADDER_N) steps = LADDER_N;
    const bool hot  = (val >= g_red_at[i]);
    const bool warn = !hot && (val >= g_yel_at[i]);
    uint32_t col = hot ? COL_RED : (warn ? COL_YELLOW : COL_CYAN);
    for (int k = 0; k < LADDER_N; k++) {
        lv_obj_set_style_bg_color(ladder[i][k], lv_color_hex(col), 0);
        lv_obj_set_style_bg_opa(ladder[i][k], (k < steps) ? LV_OPA_COVER : LV_OPA_10, 0);
    }
    {
        static int last_hot[N_GAUGES] = { -1, -1, -1, -1 };
        if ((int)hot != last_hot[i]) {
            last_hot[i] = hot;
            lv_color_t rb = lv_obj_get_style_bg_color(ladder[i][5], 0);
            lv_opa_t   ro = lv_obj_get_style_bg_opa(ladder[i][5], 0);
            ESP_LOGW(DASH_TAG, "LADDER g%d hot=%d val=%d set=0x%02X%02X%02X readback=0x%02X%02X%02X opa=%d",
                     i, (int)hot, val,
                     (unsigned)(col >> 16) & 0xFF, (unsigned)(col >> 8) & 0xFF, (unsigned)col & 0xFF,
                     rb.ch.red, rb.ch.green, rb.ch.blue, (int)ro);
        }
    }
    /* This RGB-LCD lvgl port silently drops small-area redraws of style-color
       changes on plain objects: parent (screen) invalidation flushes the frame. */
    lv_obj_invalidate(lv_obj_get_parent(ladder[i][0]));
    if (is_psi) lv_label_set_text_fmt(lbl_unit[i], "%d PSI", val);
    else        lv_label_set_text_fmt(lbl_unit[i], "%d" "\xC2\xB0" "F", val);
    lv_obj_set_style_text_color(lbl_unit[i],
        lv_color_hex(hot ? COL_RED : (warn ? COL_YELLOW : COL_CYAN_DIM)), 0);
}

static void intake_set(int val_f, bool valid)
{
    if (!lbl_iat_temp) return;

    if (valid) {
        lv_label_set_text_fmt(lbl_iat_temp, "%d" "\xC2\xB0" "F", val_f);
        lv_obj_set_style_text_color(lbl_iat_temp, lv_color_hex(COL_CYAN), 0);
    } else {
        lv_label_set_text(lbl_iat_temp, "--" "\xC2\xB0" "F");
        lv_obj_set_style_text_color(lbl_iat_temp, lv_color_hex(COL_WARN), 0);
    }

    /* Same repaint workaround as the ladders: small label-color changes can be dropped. */
    lv_obj_invalidate(lv_obj_get_parent(lbl_iat_temp));
}

static void tpms_set(int idx, int psi, bool valid)
{
    if (idx < 0 || idx >= TPMS_COUNT || !lbl_tpms[idx]) return;

    if (valid) {
        lv_label_set_text_fmt(lbl_tpms[idx], "%d", psi);
        lv_obj_set_style_text_color(lbl_tpms[idx], lv_color_hex(COL_CYAN), 0);
    } else {
        lv_label_set_text(lbl_tpms[idx], "--");
        lv_obj_set_style_text_color(lbl_tpms[idx], lv_color_hex(COL_WARN), 0);
    }

    lv_obj_invalidate(lv_obj_get_parent(lbl_tpms[idx]));
}

static void ui_update_timer_cb(lv_timer_t *t)
{
    can_state_t s;
    can_lock();
    s = g_can;
    can_unlock();

    const int64_t now_us = esp_timer_get_time();

    /* COOLANT + OIL + INTAKE refresh at ~5 s (20 x 250ms); only BOOST is fast. */
    static int slow_div = 0;
    const bool slow = (++slow_div >= 20);
    if (slow) slow_div = 0;

#if FAKE_TEMP
    static float ph = 0;
    ph += slow ? 0.12f * 20.0f : 0.12f;
    int ect   = 185 + (int)(50 * sinf(ph));             /* 135..235: crosses red */
    int boost = (int)(25 * sinf(ph * 2.3f)) + 5;        /* -20..+30 psi */
    int iat   = 110 + (int)(50 * sinf(ph * 0.4f));      /* 60..160 F */
    int eot   = 180 + (int)(60 * sinf(ph * 0.8f + 1));  /* 120..240 F */

    if (slow) {
        ladder_set(GAUGE_COOLANT, ect, COOL_MIN_F, COOL_MAX_F, true);
        ladder_set(GAUGE_OIL, eot, OIL_MIN_F, OIL_MAX_F, true);
        intake_set(iat, true);
    }
    ladder_set(GAUGE_BOOST, boost, BOOST_MIN_PSI, BOOST_MAX_PSI, true);

    for (int i = 0; i < TPMS_COUNT; i++) {
        int base = 31 + (i == TPMS_FR || i == TPMS_RL ? -1 : 0);
        int wiggle = (int)(2.5f * sinf(ph * 0.18f + i * 0.73f));
        tpms_set(i, base + wiggle, true);
    }
#else
    if (slow) {
        if (s.v_ect) ladder_set(GAUGE_COOLANT, c2f_i(s.coolant_c), COOL_MIN_F, COOL_MAX_F, true);
        else         ladder_set(GAUGE_COOLANT, 0, 0, 0, false);

        if (s.v_eot) ladder_set(GAUGE_OIL, c2f_i(s.eot_c), OIL_MIN_F, OIL_MAX_F, true);
        else         ladder_set(GAUGE_OIL, 0, 0, 0, false);

        if (s.v_iat) intake_set(c2f_i(s.iat_c), true);
        else         intake_set(0, false);
    }

    if (s.v_map) {
        int psi = (int)roundf((s.map_kpa - 101.3f) / 6.89476f);
        ladder_set(GAUGE_BOOST, psi, BOOST_MIN_PSI, BOOST_MAX_PSI, true);
    } else {
        ladder_set(GAUGE_BOOST, 0, 0, 0, false);
    }

    for (int i = 0; i < TPMS_COUNT; i++) {
        const bool fresh = (s.tpms_last_us[i] != 0) &&
                           (now_us - s.tpms_last_us[i] < TPMS_STALE_US);
        if (fresh && s.tpms_psi[i] > 0) tpms_set(i, s.tpms_psi[i], true);
        else tpms_set(i, 0, false);
    }
#endif

    /* CONNECTED indicator: on while engine/OBD replies are fresh. TPMS-only replies
       deliberately do not keep the display awake. */
    const bool online = (s.last_obd_us != 0) &&
                        (now_us - s.last_obd_us < OBD_STALE_US);
    if (online) lv_obj_clear_flag(lbl_conn, LV_OBJ_FLAG_HIDDEN);
    else        lv_obj_add_flag(lbl_conn, LV_OBJ_FLAG_HIDDEN);
}

void app_main(void)
{
    if (esp_sleep_get_wakeup_cause() == ESP_SLEEP_WAKEUP_EXT0)
        ESP_LOGI(DASH_TAG, "wake: CAN bus activity (EXT0 on GPIO%d)", (int)CAN_RX_WAKE_GPIO);

    esp_err_t nvs_err = nvs_flash_init();
    if (nvs_err == ESP_ERR_NVS_NO_FREE_PAGES || nvs_err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        nvs_flash_erase();
        nvs_err = nvs_flash_init();
    }
    ESP_ERROR_CHECK(nvs_err);

    g_can_lock = xSemaphoreCreateMutex();

    ESP_ERROR_CHECK(waveshare_esp32_s3_rgb_lcd_init());
    if (lvgl_port_lock(-1)) {
        build_ui();
        lv_timer_create(ui_update_timer_cb, 250, NULL);
        lvgl_port_unlock();
    }

    ESP_ERROR_CHECK(waveshare_twai_init());
    xTaskCreate(can_rx_task, "can_rx", 4096, NULL, 10, NULL);

    ESP_LOGI(DASH_TAG, "sonic-dash up. FAKE_TEMP=%d", FAKE_TEMP);
}
