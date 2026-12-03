/* CAN 4-gauge dash for 2015 Sonic 1.4T, styled after the OEM ice-blue cluster
 * Gauges: COOLANT (01 05) / BOOST (01 0B MAP-derived) / INTAKE (01 0F) / OIL (22 1154)
 * All temps in Fahrenheit. PIDs verified against Sonic OBDb parameter cards
 * (EOT 22 1154 = A-40 C confirmed against a real 2016 Sonic response).
 * Waveshare ESP32-S3-Touch-LCD-4.3B (800x480 RGB). TWAI GPIO15/16 @ 500 kbps
 * (onboard transceiver; CANRX doubles as EXT0 deep-sleep wake line).
 * Deep-sleeps after CAN_IDLE_S of bus silence; first dominant bit wakes the S3.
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
#include "nvs_flash.h"
#include "esp_timer.h"
#include "driver/twai.h"

#include "lvgl.h"
#include "lvgl_port.h"
#include "waveshare_rgb_lcd_port.h"
#include "waveshare_twai_port.h"

LV_FONT_DECLARE(lv_font_dseg7_64)

static const char *DASH_TAG = "sonic-dash";

/* Park-mode power: after CAN_IDLE_S with zero received frames, backlight off +
 * deep sleep. EXT0 wake on the CANRX pad going LOW = first dominant bus bit
 * (transceiver RXD idles high). Wake path = cold boot, no resume logic. */
#ifndef CAN_IDLE_S
#define CAN_IDLE_S 120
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
#define COL_RED         0xFF3B3B   /* coolant above 221 F */

/* ---------- shared state ---------- */
typedef struct {
    uint32_t frames_total;
    uint32_t err_passive;
    int16_t  coolant_c;
    int16_t  iat_c;
    int16_t  eot_c;
    uint16_t map_kpa;
    bool     v_ect, v_iat, v_eot, v_map;
    char     feed[6][48];
    int      feed_head;
} can_state_t;

static can_state_t g_can;
static SemaphoreHandle_t g_can_lock;

static void can_lock(void)   { xSemaphoreTake(g_can_lock, portMAX_DELAY); }
static void can_unlock(void) { xSemaphoreGive(g_can_lock); }

static inline int c2f_i(int c) { return (c * 9) / 5 + 32; }

/* ---------- OBD decode (ISO-TP single frames; GM replies on 0x7E7, ISO on 0x7E8..0x7EF) ---------- */
static void decode_frame(twai_message_t *m)
{
    uint32_t id = m->identifier;
    if (id < 0x7E6 || id > 0x7EF || m->extd || m->rtr || m->data_length_code < 4) return;
    uint8_t pci = m->data[0];
    if ((pci & 0xF0) != 0x00) return;                 /* single frame only */
    uint8_t mode = m->data[1];
    can_lock();
    if (mode == 0x41) {
        uint8_t pid = m->data[2];
        if (pid == 0x05) { g_can.coolant_c = (int16_t)m->data[3] - 40; g_can.v_ect = true; }
        if (pid == 0x0F) { g_can.iat_c    = (int16_t)m->data[3] - 40; g_can.v_iat = true; }
        if (pid == 0x0B) { g_can.map_kpa  = m->data[3];               g_can.v_map = true; }
    } else if (mode == 0x62 && m->data[2] == 0x11 && m->data[3] == 0x54
               && m->data_length_code >= 5) {
        g_can.eot_c = (int16_t)m->data[4] - 40;       /* GM 22 1154 EOT: A-40 C */
        g_can.v_eot = true;
    }
    can_unlock();
}

/* ---------- OBD request polling (active only when OBD_POLL defined) ---------- */
static const uint8_t obd_reqs[][4] = {
    {0x02, 0x01, 0x05, 0xCC},   /* ECT */
    {0x02, 0x01, 0x0B, 0xCC},   /* MAP */
    {0x02, 0x01, 0x0F, 0xCC},   /* IAT */
    {0x03, 0x22, 0x11, 0x54},   /* GM enhanced EOT */
};
#define N_REQS (int)(sizeof(obd_reqs) / sizeof(obd_reqs[0]))
static bool s_log_first_tx = true;
static volatile int s_tx_ok = 0;

static void poll_req(int idx)
{
    twai_message_t tx = {0};
    tx.identifier = 0x7E0;                 /* Sonic engine module (OBDb verified) */
    tx.data_length_code = 8;
    memcpy(tx.data, obd_reqs[idx], 4);
    memset(tx.data + 4, 0xCC, 4);
    if (twai_transmit(&tx, pdMS_TO_TICKS(50)) == ESP_OK)
        s_tx_ok++;
}

/* ---------- TWAI receive + poll task ---------- */
static void can_rx_task(void *arg)
{
    twai_message_t m;
    int req_i = 0;
    int64_t last_bus_us = esp_timer_get_time();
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
            last_bus_us = esp_timer_get_time();
            can_lock();
            g_can.frames_total++;
            if (m.data_length_code <= 8) {
                char line[48];
                int n = snprintf(line, sizeof(line), "%03" PRIx32 " %d  ", m.identifier, m.data_length_code);
                for (int i = 0; i < m.data_length_code && n < 40; i++)
                    n += snprintf(line + n, sizeof(line) - n, "%02X ", m.data[i]);
                g_can.feed_head = (g_can.feed_head + 5) % 6;
                strncpy(g_can.feed[g_can.feed_head], line, sizeof(g_can.feed[0]));
            }
            can_unlock();
            decode_frame(&m);
        }

#ifdef OBD_POLL
        poll_req(req_i);
        req_i = (req_i + 1) % N_REQS;
#endif

#ifndef FAKE_TEMP
        if (esp_timer_get_time() - last_bus_us > (int64_t)CAN_IDLE_S * 1000000) {
            ESP_LOGI(DASH_TAG, "CAN quiet %ds -> deep sleep (wakes on first CAN bit)", CAN_IDLE_S);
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
#define LADDER_N 12                    /* stacked bars, per-gauge ranges:
                                          COOLANT 120..240 F (red >221)
                                          BOOST  -20..+30 psi
                                          INTAKE  60..160 F
                                          OIL    120..240 F (red >250) */
#define COOL_RED_F 221
#define OIL_RED_F  250
#define BOOST_MIN_PSI (-20)
#define BOOST_MAX_PSI 30
#define IAT_MIN_F   60
#define IAT_MAX_F   160
static lv_obj_t *ladder[N_GAUGES][LADDER_N];
static const char *g_names[N_GAUGES] = {"COOLANT", "BOOST", "INTAKE", "OIL TEMP"};
static lv_obj_t *lbl_val[N_GAUGES];
static lv_obj_t *lbl_unit[N_GAUGES];
static const char *g_units[N_GAUGES] = {"\xC2\xB0" "F", "PSI", "\xC2\xB0" "F", "\xC2\xB0" "F"};
static lv_obj_t *lbl_feed[3];
static char last_feed_txt[3][48];

/* feed-strip visibility toggled by tapping the screen, persisted in NVS
 * (wake from deep sleep is a cold boot, so RAM state would be lost) */
static nvs_handle_t s_nvs;
static bool s_feed_vis = true;

static void feed_tap_cb(lv_event_t *e)
{
    (void)e;
    static int64_t last_tap_ms = 0;
    int64_t now_ms = esp_timer_get_time() / 1000;
    if (now_ms - last_tap_ms < 400) return;   /* debounce multi-fire */
    last_tap_ms = now_ms;
    s_feed_vis = !s_feed_vis;
    for (int i = 0; i < 3; i++) {
        if (s_feed_vis) lv_obj_clear_flag(lbl_feed[i], LV_OBJ_FLAG_HIDDEN);
        else            lv_obj_add_flag(lbl_feed[i], LV_OBJ_FLAG_HIDDEN);
    }
    nvs_set_u8(s_nvs, "feedvis", s_feed_vis ? 1 : 0);
    nvs_commit(s_nvs);
    ESP_LOGI(DASH_TAG, "feed strip -> %s (saved to NVS)", s_feed_vis ? "SHOWN" : "HIDDEN");
}

static void mk_box_label(lv_obj_t *parent, const char *txt, lv_coord_t cx, lv_coord_t y)
{
    lv_obj_t *b = lv_obj_create(parent);
    lv_obj_remove_style_all(b);
    lv_obj_set_size(b, LV_SIZE_CONTENT, LV_SIZE_CONTENT);
    lv_obj_set_style_bg_color(b, lv_color_hex(COL_CYAN_BOX), 0);
    lv_obj_set_style_bg_opa(b, LV_OPA_COVER, 0);
    lv_obj_set_style_radius(b, 8, 0);
    lv_obj_set_style_pad_all(b, 7, 0);
    lv_obj_align(b, LV_ALIGN_TOP_MID, cx - 400, y);
    lv_obj_t *l = lv_label_create(b);
    lv_label_set_text(l, txt);
    lv_obj_set_style_text_font(l, &lv_font_montserrat_20, 0);
    lv_obj_set_style_text_color(l, lv_color_hex(COL_CYAN), 0);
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

static void build_ui(void)
{
    lv_obj_t *scr = lv_scr_act();
    lv_obj_set_style_bg_color(scr, lv_color_hex(COL_BLUE_BASE), 0);
    lv_obj_set_style_bg_grad_color(scr, lv_color_hex(COL_BLUE_DARK), 0);
    lv_obj_set_style_bg_grad_dir(scr, LV_GRAD_DIR_VER, 0);

    /* 4 gauge columns, centres at 100/300/500/700 */
    static const lv_coord_t cols[N_GAUGES] = {100, 300, 500, 700};
    for (int i = 0; i < N_GAUGES; i++) {
        mk_box_label(scr, g_names[i], cols[i], 14);

        {
            /* every gauge = stacked-bar ladder */
            const int li = i;
            lbl_val[i] = NULL;
            lv_coord_t lad_h = 282, lad_w = 64, seg_gap = 6;
            lv_coord_t cell = (lad_h - (LADDER_N - 1) * seg_gap) / LADDER_N;
            lv_coord_t lad_y0 = 372;   /* bottom edge */
            for (int k = 0; k < LADDER_N; k++) {
                ladder[li][k] = lv_obj_create(scr);
                /* NOTE: do NOT call lv_obj_remove_style_all() here — on this LVGL 8.3
                   port, bg_color runtime updates on remove_style_all'd objects are
                   never repainted. Zero the visual parts explicitly instead. */
                lv_obj_set_style_border_width(ladder[li][k], 0, 0);
                lv_obj_set_style_shadow_width(ladder[li][k], 0, 0);
                lv_obj_set_style_outline_width(ladder[li][k], 0, 0);
                lv_obj_set_style_pad_all(ladder[li][k], 0, 0);
                lv_obj_set_scrollbar_mode(ladder[li][k], LV_SCROLLBAR_MODE_OFF);
                lv_obj_clear_flag(ladder[li][k], LV_OBJ_FLAG_SCROLLABLE);
                lv_obj_set_size(ladder[li][k], lad_w, cell);
                lv_obj_set_style_radius(ladder[li][k], 4, 0);
                lv_obj_set_style_bg_color(ladder[li][k], lv_color_hex(COL_CYAN), 0);
                lv_obj_set_style_bg_opa(ladder[li][k], LV_OPA_10, 0);
                lv_obj_set_pos(ladder[li][k], cols[i] - lad_w / 2, lad_y0 - (k + 1) * cell - k * seg_gap);
            }
        }

        lbl_unit[i] = lv_label_create(scr);
        lv_label_set_text(lbl_unit[i], g_units[i]);
        lv_obj_set_style_text_font(lbl_unit[i], &lv_font_montserrat_24, 0);
        lv_obj_set_style_text_color(lbl_unit[i], lv_color_hex(COL_CYAN_DIM), 0);
        lv_obj_align(lbl_unit[i], LV_ALIGN_TOP_MID, cols[i] - 400, 380);
    }
    mk_vline(scr, 200);
    mk_vline(scr, 400);
    mk_vline(scr, 600);

    /* feed strip: 3 rows bottom-centre */
    for (int i = 0; i < 3; i++) {
        lbl_feed[i] = lv_label_create(scr);
        lv_label_set_text(lbl_feed[i], "");
        lv_obj_set_style_text_font(lbl_feed[i], &lv_font_montserrat_16, 0);
        lv_obj_set_style_text_color(lbl_feed[i], lv_color_hex(COL_CYAN_BOX), 0);
        lv_obj_set_pos(lbl_feed[i], 215, 400 + i * 24);
        if (!s_feed_vis) lv_obj_add_flag(lbl_feed[i], LV_OBJ_FLAG_HIDDEN);
    }

    /* any press anywhere toggles the feed strip: screen handles it, plain child
       objects bubble their press events up instead of swallowing them */
    lv_obj_add_flag(scr, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_add_event_cb(scr, feed_tap_cb, LV_EVENT_PRESSED, NULL);
    for (uint32_t ci = 0; ci < lv_obj_get_child_cnt(scr); ci++)
        lv_obj_add_flag(lv_obj_get_child(scr, ci), LV_OBJ_FLAG_EVENT_BUBBLE);

    lv_obj_t *foot = lv_label_create(scr);
    lv_label_set_text(foot, "SONIC 1.4T");
    lv_obj_set_style_text_font(foot, &lv_font_montserrat_16, 0);
    lv_obj_set_style_text_color(foot, lv_color_hex(COL_CYAN_BOX), 0);
    lv_obj_align(foot, LV_ALIGN_BOTTOM_LEFT, 16, -8);
}

static const int g_red_at[N_GAUGES] = { COOL_RED_F, 0x7FFFFFFF, 0x7FFFFFFF, OIL_RED_F };

static void ladder_set(int i, int val, int vmin, int vmax, bool valid)
{
    const bool is_psi = (i == 1);
    if (!valid) {
        for (int k = 0; k < LADDER_N; k++)
            lv_obj_set_style_bg_opa(ladder[i][k], LV_OPA_10, 0);
        lv_label_set_text(lbl_unit[i], is_psi ? "-- PSI" : "--\xC2\xB0" "F");
        lv_obj_set_style_text_color(lbl_unit[i], lv_color_hex(COL_WARN), 0);
        return;
    }
    int steps = (val - vmin) * LADDER_N / (vmax - vmin);
    if (steps < 0) steps = 0;
    if (steps > LADDER_N) steps = LADDER_N;
    bool hot = (val > g_red_at[i]);
    uint32_t col = hot ? COL_RED : COL_CYAN;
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
    else        lv_label_set_text_fmt(lbl_unit[i], "%d\xC2\xB0" "F", val);
    lv_obj_set_style_text_color(lbl_unit[i], lv_color_hex(hot ? COL_RED : COL_CYAN_DIM), 0);
}

static void ui_update_timer_cb(lv_timer_t *t)
{
    can_state_t s;
    can_lock();
    s = g_can;
    can_unlock();

    char b[24]; (void)b;
    /* COOLANT + INTAKE + OIL refresh at 5 s (20 x 250ms); only BOOST is fast */
    static int slow_div = 0;
    const bool slow = (++slow_div >= 20);
    if (slow) slow_div = 0;
#if FAKE_TEMP
    static float ph = 0;
    ph += slow ? 0.12f * 20.0f : 0.12f;
    int ect   = 185 + (int)(50 * sinf(ph));          /* 135..235: crosses red */
    int boost = (int)(25 * sinf(ph * 2.3f)) + 5;     /* -20..+30 psi */
    int iat   = 110 + (int)(50 * sinf(ph * 0.4f));   /* 60..160 F */
    int eot   = 180 + (int)(60 * sinf(ph * 0.8f + 1)); /* 120..240 F */
    if (slow) {
        ladder_set(0, ect,   120, 240, true);
        ladder_set(2, iat,   IAT_MIN_F, IAT_MAX_F, true);
        ladder_set(3, eot,   120, 240, true);
    }
    ladder_set(1, boost, BOOST_MIN_PSI, BOOST_MAX_PSI, true);
#else
    if (slow) {
        if (s.v_ect) ladder_set(0, c2f_i(s.coolant_c), 120, 240, true);
        else         ladder_set(0, 0, 0, 0, false);
        if (s.v_iat) ladder_set(2, c2f_i(s.iat_c), IAT_MIN_F, IAT_MAX_F, true);
        else         ladder_set(2, 0, 0, 0, false);
        if (s.v_eot) ladder_set(3, c2f_i(s.eot_c), 120, 240, true);
        else         ladder_set(3, 0, 0, 0, false);
    }
    if (s.v_map) {
        int psi = (int)roundf((s.map_kpa - 101.3f) / 6.89476f);
        ladder_set(1, psi, BOOST_MIN_PSI, BOOST_MAX_PSI, true);
    } else ladder_set(1, 0, 0, 0, false);
#endif

    for (int i = 0; i < 3; i++) {
        const char *txt = s.feed[(s.feed_head + 5 - i + 6) % 6];
        if (txt[0] && strcmp(txt, last_feed_txt[i]) != 0) {
            lv_label_set_text(lbl_feed[i], txt);
            strncpy(last_feed_txt[i], txt, sizeof(last_feed_txt[i]) - 1);
            last_feed_txt[i][sizeof(last_feed_txt[i]) - 1] = '\0';
        }
    }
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
    ESP_ERROR_CHECK(nvs_open("dash", NVS_READWRITE, &s_nvs));
    uint8_t vis = 1;
    nvs_get_u8(s_nvs, "feedvis", &vis);   /* absent key -> default shown */
    s_feed_vis = vis != 0;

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
