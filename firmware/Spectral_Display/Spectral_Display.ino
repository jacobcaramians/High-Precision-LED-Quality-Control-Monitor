/*
 * ============================================================================
 *  AS7341 CCT TESTER - DISPLAY   (Elecrow CrowPanel 7.0" ESP32-S3)
 * ============================================================================
 *  Receives the wand's AS7341 readings over ESP-NOW and works out the
 *  colour temperature (CCT) of the light:
 *
 *    F1-F8 counts --(3x8 matrix)--> CIE XYZ --> (u,v) --> CCT + Duv
 *
 *  CCT is found by searching the Planckian (black-body) locus for the closest
 *  point, so it also gives Duv: how far the light is above (green) or below
 *  (pink) the locus.
 *
 *  Screen:
 *    - CCT in large digits, Duv, and a GREEN / PINK TINT flag
 *    - Closest production CCT (2700, 3000, 3500 ... 6500 K) and the difference
 *    - TOO DARK / SATURATED / NOT A WHITE LIGHT instead of a wrong number
 *    - Spectrum bar chart (F1-F8 + NIR), auto-scaled
 *    - Wand link status, HOLD and COUNTS / % OF PEAK buttons
 *
 *  CALIBRATION: XYZ_MATRIX below was computed from the AS7341 datasheet filter
 *  curves. Each wand's table (CCT_CAL_TABLE, CCT_CAL_TABLE_SPARE) then corrects
 *  the CCT against an Everfine reference: about ±90 K on standard LEDs, and
 *  90-140 K warm on red-heavy (production-type) LEDs - see the tables. Duv is
 *  shown uncorrected (AS7341 Duv is good to about ±0.005).
 *  The tables are hardcoded on purpose so they can't be changed from the screen.
 *
 *  Arduino IDE: ESP32S3 Dev Module, PSRAM: OPI PSRAM, Flash 4MB, Huge APP,
 *               USB CDC On Boot: DISABLED (touch uses the USB pins, GPIO19/20)
 *  Libraries: ESP32_Display_Panel (CrowPanel 7.0), lvgl 8.4.x
 *  Optional: set LV_FONT_MONTSERRAT_48 to 1 in lv_conf.h for a bigger CCT.
 * ============================================================================
 */

#include <Arduino.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <math.h>
#include <esp_display_panel.hpp>
#include <lvgl.h>
#include <Preferences.h>

using namespace esp_panel::board;
using namespace esp_panel::drivers;

// ─── Settings ────────────────────────────────────────────────────────────────
#define WIFI_CHANNEL         1      // must match the wand
#define EXPECTED_WAND_ID     0      // 0 = accept any wand
#define LINK_TIMEOUT_MS      2000   // no packet for this long = NO SIGNAL (wand sends 2/s)
#define WAND_LOST_MS         6000   // silent this long (and it didn't say it was going
                                    // to sleep) = NOT DETECTED: search for a wand
#define SEARCH_BURST_MS      8000   // each search calls for this long (a sleeping wand
                                    // listens every 5 s)
#define SEARCH_RETRY_MS      30000  // nothing found: search again this often
#define WAND_SLEEP_CHECK_MS  5000   // must match SLEEP_CHECK_MS in the wand
#define WAKE_BURST_MS        (WAND_SLEEP_CHECK_MS + 3000)  // keep calling the wand this long
#define WAKE_SEND_EVERY_MS   20     // wake-up message rate while calling
#define WAND_IDLE_MIN        5      // must match IDLE_BEFORE_SLEEP_MS in the wand (minutes)
#define CHART_MIN_PERIOD_MS  50     // redraw at most 20x a second
#define AUTOSCALE_SHRINK_MS  3000   // wait before zooming the chart back in

#define CCT_AVERAGE_N        4      // readings averaged for CCT (4 = 2 s at 2 packets/s)
#define MIN_SIGNAL_COUNTS    300    // brightest of F1-F8 below this = TOO DARK
#define SATURATION_COUNTS    65535  // AS7341 full scale
#define CCT_MIN_K            1500   // outside this range = NOT A WHITE LIGHT
#define CCT_MAX_K            12000
#define DUV_WHITE_LIMIT      0.020f // |Duv| above this = NOT A WHITE LIGHT
#define DUV_TINT_LIMIT       0.006f // |Duv| above this = GREEN / PINK TINT warning
#define STD_TOLERANCE_K      100    // default CCT tolerance (changeable in Settings)
#define MEASURE_MS           3000   // MEASURE button: average this long, then freeze
#define MEASURE_GIVE_UP_MS   12000  // no steady 3 s within this long = give up
#define STEADY_CCT_K         60     // during MEASURE, a reading this far from the first
#define STEADY_CCT_PCT       2.0f   //   (or this %, whichever is bigger) = wand moved
#define STEADY_DUV           0.003f //   ... or tint changed by this much
#define STEADY_BRIGHT_PCT    15     //   ... or brightness changed by this %
#define ALLOW_MISSING_SENSOR 0      // 1 = still record results with a sensor failed
                                    //     (from the ones left); 0 = refuse
#define BACKLIGHT_PIN        2      // CrowPanel 7.0 backlight (PWM for brightness)
#define DIM_BRIGHTNESS_PCT   10     // brightness while the wand sleeps (if enabled)

#define SCREEN_W 800
#define SCREEN_H 480

// RGB panel timing. If text still glitches / shifts, try 12 MHz.
// Lower = steadier but more flicker; 16 MHz is the library default.
#define DISPLAY_PCLK_HZ      (14 * 1000 * 1000)
#define DISPLAY_BOUNCE_LINES 20     // library default is 10; more = steadier

#if LV_FONT_MONTSERRAT_48
  #define CCT_FONT (&lv_font_montserrat_48)
#else
  #define CCT_FONT (&lv_font_montserrat_28)
#endif
LV_FONT_DECLARE(cct_big_96);        // cct_big_96.c: big digits for the channels-hidden view

// ─── Packet format: MUST match the wand exactly ─────────────────────────────
#define NUM_CH 11

typedef struct struct_message {
  uint8_t  wand_id;
  uint16_t s1_channels[NUM_CH];
} struct_message;                   // 24 bytes

// Short control message: wand says "asleep", display says "wake up"
#define CTRL_MAGIC 0xC7A5
enum { CTRL_ASLEEP = 1, CTRL_WAKE = 2, CTRL_SLEEP = 3 };   // CTRL_SLEEP: display tells a wand to sleep
typedef struct __attribute__((packed)) {
  uint16_t magic;
  uint8_t  type;
  uint8_t  wand_id;                 // CTRL_WAKE: 0 = any wand
} ctrl_packet_t;                    // 4 bytes

// ─── Channel order: MUST match the order the wand fills s1_channels[] ───────
struct Channel {
  const char *name;
  uint16_t    nm;       // centre wavelength (0 = not a single band)
  uint32_t    colour;   // bar colour
  bool        on_chart; // false = shown in the info line instead
};

static const Channel CH[NUM_CH] = {
  { "F1",    415, 0x8A2BE2, true  },   // violet
  { "F2",    445, 0x4B4BFF, true  },   // indigo
  { "F3",    480, 0x009DFF, true  },   // blue
  { "F4",    515, 0x00D4A0, true  },   // cyan
  { "F5",    555, 0x7CE000, true  },   // green
  { "F6",    590, 0xFFD000, true  },   // yellow
  { "F7",    630, 0xFF7A00, true  },   // orange
  { "F8",    680, 0xE81E1E, true  },   // red
  { "Clear",   0, 0xD0D0D0, false },
  { "NIR",   910, 0x9E3B3B, true  },
  { "Status",  0, 0x808080, false },  // wand status word, decoded below
};

// Channel 10 = wand status (must match the wand):
//   bit 15 = 1 (status present), bits 12-14 = sensors that DISAGREE with the
//   others (mismatch), bits 8-11 = gain (0 = 0.5x ... 10 = 512x),
//   bits 4-6 = sensors fitted, bits 0-2 = sensors that answered
#define STATUS_CH 10
static const char *GAIN_NAME[] = {"0.5x", "1x", "2x", "4x", "8x", "16x",
                                  "32x", "64x", "128x", "256x", "512x", "?", "?", "?", "?", "?"};
#define status_valid(st)  (((st) & 0x8000) != 0)
#define status_gain(st)   (((st) >> 8) & 0x0F)
#define status_fitted(st) (((st) >> 4) & 0x07)
#define status_ok(st)     ((st) & 0x07)
#define status_mismatch(st) (status_valid(st) ? (((st) >> 12) & 0x07) : 0)
#define status_missing(st)  (status_valid(st) ? (status_fitted(st) & ~status_ok(st) & 0x07) : 0)


// Production CCTs to compare against
static const uint16_t STD_CCTS[] = {2700, 3000, 3500, 4000, 5000, 5500, 6000, 6500};
#define N_STD ((int)(sizeof(STD_CCTS) / sizeof(STD_CCTS[0])))


// ─── Settings (changed on the Settings screen, kept in flash) ────────────────
#define SETTINGS_VERSION 3
struct Settings {
  uint8_t  version;
  uint8_t  pf_mode;          // 1 = PASS / FAIL mode
  uint8_t  target_is_ref;    // 1 = target copied from a reference fitting
  uint8_t  dim_sleep;        // 1 = dim the screen while the wand sleeps
  uint16_t target_k;         // target CCT
  uint16_t tol_k;            // CCT tolerance, +/- K
  uint8_t  tol_duv_milli;    // Duv tolerance, +/- (x 0.001)
  uint8_t  brightness;       // screen brightness, %
  uint8_t  hide_channels;    // 1 = spectrum chart hidden, big readout instead
  float    target_duv;       // target Duv (0, or the reference fitting's)
  uint32_t n_pass, n_fail;   // PASS / FAIL counters
};
// Calibration is NOT a setting: it's fixed in CCT_CAL_TABLE below so it
// can't be changed from the screen.
static Settings cfg;

// Result of comparing a reading with the target (PASS / FAIL mode)
struct Verdict {
  bool  valid;          // false = nothing to judge (no data, too dark ...)
  bool  pass;
  int   dk;             // CCT - target
  float dduv;           // Duv - target Duv
  char  why[48];        // reason for a FAIL
};



// ==== CCT MATH BEGIN =========================================================

// F1-F8 counts -> CIE 1931 XYZ. Least-squares fit of the AS7341 datasheet
// filter curves to the CIE colour matching functions, over black-body,
// daylight and ~160 white-LED spectra (2200-7500 K).
static const float XYZ_MATRIX[3][8] = {
  {+4.827035e-02f, +3.876908e+00f, +7.099804e-01f, -3.304249e-02f, +2.286100e+00f, +6.673965e+00f, +2.736744e+00f, -1.072854e-02f},
  {-2.003481e-02f, +4.783857e-01f, +2.310420e-01f, +3.329935e+00f, +6.165105e+00f, +4.243908e+00f, +1.049866e+00f, -6.105426e-03f},
  {+2.878717e-01f, +1.971823e+01f, +5.223836e+00f, -1.237180e+00f, +1.141298e+00f, -4.236220e-01f, +4.082031e-02f, -1.562346e-02f},
};

// Calibration against your reference meter (Everfine), corrects CCT AND Duv.
// One row per light, low to high CCT:
//   {CCT this tester reads (raw), Everfine CCT, Duv this tester reads (raw), Everfine Duv}
// "Raw" = the uncalibrated values: the MEASURE line in the Serial Monitor prints
// them (raw_cct, raw_duv). The calibration sheet generates these lines for you.
//
// EACH WAND HAS ITS OWN TABLE: every set of AS7341s reads a little differently,
// so the table is picked by the wand ID in each packet (WAND_ID in the wand
// sketch). A wand with no table of its own uses wand 1's.
//
// CALIBRATION, 2026-12-18. Fitted to all Everfine captures of BOTH kinds of
// LED: 7 standard lights (both wands) and 3 red-heavy, production-type lights
// (spare wand). Production is a mix of the two, and no correction tested
// (tables, red-content terms, a refitted colour matrix) could tell them apart
// with this data, so each wand gets one straight-line correction that sits
// between them. Expected error, from leave-one-light-out tests:
//   standard LEDs        within about +/-90 K
//   red-heavy LEDs       0 to 120 K warm (CCT too low), depending on the LED
// More production-type captures would let this be improved.
// Duv correction is OFF (Duv columns equal): it made Duv worse.
//
// WAND 1
static const int   CCT_CAL_POINTS = 6;
static const float CCT_CAL_TABLE[][4] = {
  {2000.0f, 1712.0f, 0.0f, 0.0f},
  {3000.0f, 2722.0f, 0.0f, 0.0f},
  {4000.0f, 3731.0f, 0.0f, 0.0f},
  {5000.0f, 4740.0f, 0.0f, 0.0f},
  {6000.0f, 5750.0f, 0.0f, 0.0f},
  {7000.0f, 6759.0f, 0.0f, 0.0f},
};
// Wand 1's previous table (standard LEDs only, 2026-12-07), for reference:
//   {2592,2281} {3000,2695} {3202,2893} {3521,3301} {3845,3632} {5263,4962} {5647,5413}

// SPARE WAND (its own sensor correction is in the wand sketch). Includes a
// third production-type light (2938 K, added 2026-12-18 afternoon).
static const int   CCT_CAL_POINTS_SPARE = 6;
static const float CCT_CAL_TABLE_SPARE[][4] = {
  {2000.0f, 1790.0f, 0.0f, 0.0f},
  {3000.0f, 2799.0f, 0.0f, 0.0f},
  {4000.0f, 3807.0f, 0.0f, 0.0f},
  {5000.0f, 4816.0f, 0.0f, 0.0f},
  {6000.0f, 5824.0f, 0.0f, 0.0f},
  {7000.0f, 6833.0f, 0.0f, 0.0f},
};

// Wand IDs (WAND_ID in the wand sketch): 1 = wand 1, 2 = the spare wand
#define MAIN_WAND   1
#define SPARE_WAND  2

// Names shown on screen and in the Serial Monitor
static const char *wand_name(uint8_t id) { return id == SPARE_WAND ? "Spare wand" : "Wand 1"; }      // start of a sentence
static const char *wand_lc(uint8_t id)   { return id == SPARE_WAND ? "the spare wand" : "wand 1"; }  // mid-sentence
static const char *wand_up(uint8_t id)   { return id == SPARE_WAND ? "SPARE WAND" : "WAND 1"; }      // top bar, titles

static uint8_t cur_wand = 1;                 // wand ID of the latest packet
static bool    cur_wand_seen = false;        // a packet has set cur_wand

// Calibration table for a wand, and whether it really is that wand's own
static bool cal_table(uint8_t wand, const float (**t)[4], int *n) {
  if (wand == SPARE_WAND && CCT_CAL_POINTS_SPARE > 0) { *t = CCT_CAL_TABLE_SPARE; *n = CCT_CAL_POINTS_SPARE; return true; }
  *t = CCT_CAL_TABLE;
  *n = CCT_CAL_POINTS;
  return wand == 1 || wand == 0;
}
#define wand_calibrated(w)  ((w) <= 1 || ((w) == SPARE_WAND && CCT_CAL_POINTS_SPARE > 0))

static void counts_to_xyz(const float f[8], double xyz[3]) {
  for (int r = 0; r < 3; r++) {
    double s = 0;
    for (int c = 0; c < 8; c++) s += (double)XYZ_MATRIX[r][c] * f[c];
    xyz[r] = s;
  }
}

// Planckian locus in CIE 1960 (u,v), Krystek's approximation (1000-15000 K)
static void planck_uv(double T, double *u, double *v) {
  *u = (0.860117757 + 1.54118254e-4 * T + 1.28641212e-7 * T * T) /
       (1.0 + 8.42420235e-4 * T + 7.08145163e-7 * T * T);
  *v = (0.317398726 + 4.22806245e-5 * T + 4.20481691e-8 * T * T) /
       (1.0 - 2.89741816e-5 * T + 1.61456053e-7 * T * T);
}

static double locus_dist2(double u, double v, double mired) {
  double lu, lv;
  planck_uv(1e6 / mired, &lu, &lv);
  return (u - lu) * (u - lu) + (v - lv) * (v - lv);
}

// XYZ -> CCT (K) and Duv. Returns false if the colour has no sensible CCT.
static bool xyz_to_cct(const double xyz[3], double *cct, double *duv) {
  double den = xyz[0] + 15.0 * xyz[1] + 3.0 * xyz[2];
  if (den <= 0 || xyz[1] <= 0) return false;
  double u = 4.0 * xyz[0] / den;
  double v = 6.0 * xyz[1] / den;

  // Coarse scan in mired (even spacing in perceived colour), then refine
  const double lo = 1e6 / 15000.0, hi = 1e6 / 1000.0;
  const int    N  = 200;
  double best = lo, best_d = 1e9;
  for (int i = 0; i < N; i++) {
    double m = lo + (hi - lo) * i / (N - 1);
    double d = locus_dist2(u, v, m);
    if (d < best_d) { best_d = d; best = m; }
  }
  double step = (hi - lo) / (N - 1);
  double a = fmax(lo, best - step), b = fmin(hi, best + step);
  for (int i = 0; i < 40; i++) {                     // golden-section search
    double m1 = a + (b - a) * 0.381966, m2 = a + (b - a) * 0.618034;
    if (locus_dist2(u, v, m1) < locus_dist2(u, v, m2)) b = m2; else a = m1;
  }
  double T = 1e6 / ((a + b) / 2);
  double lu, lv;
  planck_uv(T, &lu, &lv);
  double d = sqrt((u - lu) * (u - lu) + (v - lv) * (v - lv));
  *cct = T;
  *duv = (v > lv) ? d : -d;
  return (T > 1000.5 && T < 14999.5);                // hit the end of the search
}

// Piecewise-linear calibration (same method as your SEN0611 tester).
// CCT: interpolated between the table rows by the raw CCT.
// Duv: the Duv offset (Everfine - tester) is interpolated the same way and added.
// Outside the table the nearest end row's offsets are used; one row = plain offsets.
static void calibrate(float raw_k, float raw_duv, float *k, float *duv) {
  const float (*t)[4];
  int n;
  cal_table(cur_wand, &t, &n);
  *k = raw_k;
  *duv = raw_duv;
  if (n <= 0) return;
  if (raw_k <= t[0][0]) {
    *k = raw_k + (t[0][1] - t[0][0]);
    *duv = raw_duv + (t[0][3] - t[0][2]);
    return;
  }
  if (raw_k >= t[n - 1][0]) {
    *k = raw_k + (t[n - 1][1] - t[n - 1][0]);
    *duv = raw_duv + (t[n - 1][3] - t[n - 1][2]);
    return;
  }
  for (int i = 0; i < n - 1; i++) {
    if (raw_k >= t[i][0] && raw_k <= t[i + 1][0]) {
      float f = (raw_k - t[i][0]) / (t[i + 1][0] - t[i][0]);
      *k   = t[i][1] + f * (t[i + 1][1] - t[i][1]);
      float off0 = t[i][3] - t[i][2], off1 = t[i + 1][3] - t[i + 1][2];
      *duv = raw_duv + off0 + f * (off1 - off0);
      return;
    }
  }
}

// ==== CCT MATH END ===========================================================


// ─── Received data (shared between the ESP-NOW callback and loop) ───────────
static portMUX_TYPE   rx_lock     = portMUX_INITIALIZER_UNLOCKED;
static struct_message rx_pkt;
static bool           rx_new      = false;
static int            rx_rssi     = 0;
static uint32_t       rx_last_ms  = 0;
static uint32_t       rx_count    = 0;
static uint32_t       rx_bad_size = 0;
static int            rx_bad_len  = 0;
static uint32_t       rx_wrong_id = 0;
static uint8_t        rx_mac[6]   = {0};
static uint32_t       rx_asleep_ms = 0;     // last "wand asleep" message
static uint8_t        rx_active_wand = 0;   // wand the display is locked onto (0 = none yet)
static uint8_t        rx_pref_wand   = 1;   // wand in use: the one a tap wakes (kept in NVS)
static uint8_t        rx_other_wand  = 0;   // another wand heard while locked on
static uint32_t       rx_other_ms    = 0;   // when it was last heard

static bool espnow_ok = false;

static Preferences prefs;

static void cfg_defaults() {
  memset(&cfg, 0, sizeof(cfg));
  cfg.version       = SETTINGS_VERSION;
  cfg.pf_mode       = 1;                    // PASS / FAIL mode on by default
  cfg.target_k      = 3000;
  cfg.tol_k         = STD_TOLERANCE_K;
  cfg.tol_duv_milli = (uint8_t)lroundf(DUV_TINT_LIMIT * 1000);
  cfg.brightness    = 100;
  cfg.dim_sleep     = 1;
}

static void cfg_load() {
  prefs.begin("ccttester", false);
  if (prefs.getBytesLength("cfg") == sizeof(cfg)) {
    prefs.getBytes("cfg", &cfg, sizeof(cfg));
    if (cfg.version == SETTINGS_VERSION) return;
  }
  cfg_defaults();                            // first boot, or the layout changed
}

static void wand_pref_load() {
  rx_pref_wand = prefs.getUChar("wand", 1);
  if (rx_pref_wand < 1 || rx_pref_wand > 2) rx_pref_wand = 1;
  cur_wand = rx_pref_wand;
}

static void cfg_save() {
  prefs.putBytes("cfg", &cfg, sizeof(cfg));
}

// ─── Display ─────────────────────────────────────────────────────────────────
static Board              *board      = nullptr;
static bool                display_ok = false;
static lv_disp_draw_buf_t  draw_buf;
static lv_color_t          lvgl_buf[SCREEN_W * SCREEN_H / 10];

// ─── UI objects ──────────────────────────────────────────────────────────────
#define CHART_RANGE 1000

static lv_obj_t          *chart = nullptr;
static lv_chart_series_t *ser   = nullptr;
static lv_obj_t *lbl_link, *lbl_warn, *lbl_info, *lbl_overlay;
static lv_obj_t *wake_layer = nullptr, *lbl_wake = nullptr;   // "sleep mode" popup
static lv_obj_t *btn_wake = nullptr, *lbl_wake_btn = nullptr;
enum WakeUi { WAKE_UI_ASLEEP, WAKE_UI_WAKING, WAKE_UI_FAILED };
static void set_wake_ui(WakeUi st);
static uint32_t  wake_until = 0;                              // calling the wand until
static uint8_t   wake_id    = 0;                              // wand being called (0 = any)
static bool      wake_any_next = false;                       // after a failed call: call any wand
static uint8_t   switch_to   = 0;                             // Settings "switch wand": target
static uint8_t   switch_from = 0;                             // ... and the wand before
static uint32_t  search_until = 0;                            // NOT DETECTED: calling any wand until
static uint32_t  search_next  = 0;                            // ... next automatic search
static bool      search_now   = false;                        // SEARCH NOW pressed
static void lost_search_cb(lv_event_t *e) { search_now = true; }
static void build_wake_layer();
static lv_obj_t *lbl_cct, *lbl_cct_sub, *lbl_std, *lbl_std_sub;
static lv_obj_t *btn_hold, *lbl_hold, *btn_scale, *lbl_scale;
static lv_obj_t *card_cct, *card_std, *lbl_std_title, *lbl_cct_title, *lbl_counts, *btn_gear;
static lv_obj_t *btn_switch_main = nullptr, *lbl_switch_main = nullptr;   // top bar: switch wand
static lv_obj_t *lost_layer = nullptr, *lbl_lost_title, *lbl_lost_msg, *btn_lost;  // NOT DETECTED popup
static lv_obj_t *dd_main = nullptr;                           // target picker (main screen)
static lv_obj_t *btn_chan = nullptr, *lbl_chan = nullptr;     // show / hide channels
static lv_obj_t *lbl_toast = nullptr;                         // short messages
static uint32_t  toast_until = 0;
static lv_obj_t *set_panel = nullptr;                         // Settings screen
static lv_obj_t *warm_layer = nullptr;                        // warm-up reminder at power-up
static void open_settings();
static void restack();
static void switch_wand_cb(lv_event_t *e);
static void show_warmup_reminder();


// ─── Only redraw what changed ───────────────────────────────────────────────
// Setting a label to the text / colour it already has still makes LVGL redraw
// it. Fewer redraws = less PSRAM traffic = no glitching on the RGB panel.
static void label_set(lv_obj_t *l, const char *txt) {
  if (strcmp(lv_label_get_text(l), txt) != 0) lv_label_set_text(l, txt);
}
static void label_fmt(lv_obj_t *l, const char *fmt, ...) {
  char buf[160];
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(buf, sizeof(buf), fmt, ap);
  va_end(ap);
  label_set(l, buf);
}
static void label_color(lv_obj_t *l, uint32_t hex) {
  lv_color_t c = lv_color_hex(hex);
  if (lv_obj_get_style_text_color(l, 0).full != c.full) lv_obj_set_style_text_color(l, c, 0);
}
static void label_font(lv_obj_t *l, const lv_font_t *f) {
  if (lv_obj_get_style_text_font(l, 0) != f) lv_obj_set_style_text_font(l, f, 0);
}

static uint8_t chart_map[NUM_CH];
static uint8_t chart_n = 0;

// ─── State ───────────────────────────────────────────────────────────────────
enum CctState { CCT_NO_DATA, CCT_OK, CCT_TOO_DARK, CCT_SATURATED, CCT_NOT_WHITE, CCT_SENSOR_FAULT };

static uint16_t ch_val[NUM_CH] = {0};
static bool     have_data   = false;
static bool     hold        = false;
static bool     normalise   = false;
static bool     link_ok     = false;
static uint32_t y_full      = 1000;
static uint32_t shrink_since = 0;

static CctState cct_state = CCT_NO_DATA;
static float    cct_k     = 0;       // calibrated CCT
static float    cct_raw   = 0;       // before calibration (for Serial / calibrating)
static float    cct_duv   = 0;       // calibrated Duv
static float    duv_raw   = 0;       // before calibration
static double   xyz_hist[CCT_AVERAGE_N][3];
static int      xyz_count = 0, xyz_next = 0;
static double   last_xyz[3];         // this packet's XYZ (for MEASURE)
static bool     last_xyz_ok = false;

// PASS / FAIL mode: MEASURE averages for MEASURE_MS, then freezes the result
enum MeasState { MEAS_IDLE, MEAS_RUNNING, MEAS_DONE };
static MeasState   meas_state = MEAS_IDLE;
static uint32_t    meas_start = 0;
static double      meas_xyz[3];
static int         meas_n     = 0;
static uint32_t    meas_first_ms = 0;   // when MEASURE was pressed (for giving up)
static uint32_t    meas_moved_ms = 0;   // last time the wand moved during MEASURE
static uint32_t    meas_mismatch_ms = 0;   // last time sensors disagreed during MEASURE
static uint8_t     meas_mismatch_mask = 0;
static uint32_t    meas_failed_ms = 0;     // last time a sensor was missing during MEASURE
static uint8_t     meas_failed_mask = 0;
static double      meas_T0 = 0, meas_duv0 = 0, meas_Y0 = 0;   // first reading of this try
static const char *meas_msg   = "";     // shown under the verdict after a failed MEASURE
static double      meas_ref_T = 0;      // measured fitting's raw CCT and brightness (Y),
static double      meas_ref_Y = 0;      //   to spot when the wand moves to the next one
static double      meas_ref_duv = 0;
static int         change_count = 0;    // consecutive readings that look like a new light

static bool settings_open = false;


// ═════════════════════════════════════════════════════════════════════════════
//  ESP-NOW
// ═════════════════════════════════════════════════════════════════════════════

static void on_data_recv(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
  portENTER_CRITICAL(&rx_lock);
  if (len == (int)sizeof(ctrl_packet_t)) {
    ctrl_packet_t c;
    memcpy(&c, data, sizeof(c));
    if (c.magic == CTRL_MAGIC && c.type == CTRL_ASLEEP &&
        (EXPECTED_WAND_ID == 0 || c.wand_id == EXPECTED_WAND_ID) &&
        (rx_active_wand == 0 || c.wand_id == rx_active_wand)) {   // not the spare going to sleep
      rx_asleep_ms = millis();
    }
  } else if (len != (int)sizeof(struct_message)) {
    rx_bad_size++;
    rx_bad_len = len;
  } else if (EXPECTED_WAND_ID != 0 && data[0] != EXPECTED_WAND_ID) {
    rx_wrong_id++;
  } else if (rx_active_wand != 0 && data[0] != rx_active_wand && data[0] != rx_pref_wand &&
             millis() - rx_last_ms < LINK_TIMEOUT_MS) {
    // Two wands on at once: stay with the one in use, so their readings never
    // mix (the loop sends the other one to sleep). Another wand is taken only
    // if it's the one picked in Settings, or once this one goes quiet.
    rx_other_wand = data[0];
    rx_other_ms   = millis();
  } else {
    rx_active_wand = data[0];
    memcpy(&rx_pkt, data, sizeof(rx_pkt));
    memcpy(rx_mac, info->src_addr, 6);
    rx_rssi    = info->rx_ctrl ? info->rx_ctrl->rssi : 0;
    rx_last_ms = millis();
    rx_count++;
    rx_new     = true;
  }
  portEXIT_CRITICAL(&rx_lock);
}

static bool init_espnow() {
  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  WiFi.setSleep(false);
  esp_wifi_set_channel(WIFI_CHANNEL, WIFI_SECOND_CHAN_NONE);
  Serial.print("Display MAC: ");
  Serial.println(WiFi.macAddress());

  if (esp_now_init() != ESP_OK) {
    Serial.println("ESP-NOW init FAILED");
    return false;
  }
  esp_now_register_recv_cb(on_data_recv);

  // Broadcast peer, so the display can send wake-up messages to a sleeping wand
  static const uint8_t bcast[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
  esp_now_peer_info_t peer = {};
  memcpy(peer.peer_addr, bcast, 6);
  peer.channel = 0;
  peer.ifidx   = WIFI_IF_STA;
  peer.encrypt = false;
  if (esp_now_add_peer(&peer) != ESP_OK) Serial.println("Couldn't add broadcast peer (wake-up won't work)");

  Serial.printf("ESP-NOW listening on channel %d for %u-byte packets\n",
                WIFI_CHANNEL, (unsigned)sizeof(struct_message));
  return true;
}


// ═════════════════════════════════════════════════════════════════════════════
//  CCT processing
// ═════════════════════════════════════════════════════════════════════════════

static void process_cct() {
  last_xyz_ok = false;
  // Validity checks on the raw counts
  uint16_t peak = 0;
  bool saturated = false;
  for (int i = 0; i < 8; i++) {
    peak = max(peak, ch_val[i]);
    if (ch_val[i] >= SATURATION_COUNTS) saturated = true;
  }
  if (ch_val[8] >= SATURATION_COUNTS) saturated = true;    // Clear

  uint16_t st = ch_val[STATUS_CH];
  if (status_valid(st) && status_ok(st) == 0) { cct_state = CCT_SENSOR_FAULT; xyz_count = 0; return; }
  if (saturated)                      { cct_state = CCT_SATURATED; xyz_count = 0; return; }
  if (peak < MIN_SIGNAL_COUNTS)       { cct_state = CCT_TOO_DARK;  xyz_count = 0; return; }

  // XYZ for this reading, then the average of the last CCT_AVERAGE_N
  float f[8];
  for (int i = 0; i < 8; i++) f[i] = ch_val[i];
  counts_to_xyz(f, xyz_hist[xyz_next]);
  memcpy(last_xyz, xyz_hist[xyz_next], sizeof(last_xyz));
  last_xyz_ok = true;
  xyz_next = (xyz_next + 1) % CCT_AVERAGE_N;
  if (xyz_count < CCT_AVERAGE_N) xyz_count++;

  double avg[3] = {0, 0, 0};
  for (int k = 0; k < xyz_count; k++) {
    int idx = (xyz_next - 1 - k + CCT_AVERAGE_N) % CCT_AVERAGE_N;
    for (int r = 0; r < 3; r++) avg[r] += xyz_hist[idx][r];
  }

  double T = 0, duv = 0;
  bool ok = xyz_to_cct(avg, &T, &duv);
  cct_raw = (float)T;
  duv_raw = (float)duv;
  cct_duv = (float)duv;
  if (!ok || T < CCT_MIN_K || T > CCT_MAX_K || fabs(duv) > DUV_WHITE_LIMIT) {
    cct_state = CCT_NOT_WHITE;
    return;
  }
  calibrate(cct_raw, duv_raw, &cct_k, &cct_duv);
  cct_state = CCT_OK;
}

// True once the last CCT_AVERAGE_N readings agree, i.e. the wand is held
// steady on one light (used before saving a calibration point or reference)
static bool reading_steady() {
  if (cct_state != CCT_OK || xyz_count < CCT_AVERAGE_N) return false;
  double lo = 1e9, hi = 0;
  for (int k = 0; k < CCT_AVERAGE_N; k++) {
    double T, d;
    if (!xyz_to_cct(xyz_hist[k], &T, &d)) return false;
    lo = fmin(lo, T);
    hi = fmax(hi, T);
  }
  return (hi - lo) <= fmax(80.0, 0.03 * cct_raw);
}

static uint16_t closest_std(float cct) {
  uint16_t best = STD_CCTS[0];
  for (uint16_t s : STD_CCTS) if (fabsf(cct - s) < fabsf(cct - best)) best = s;
  return best;
}

// ─── PASS / FAIL ─────────────────────────────────────────────────────────────
static Verdict get_verdict() {
  Verdict v = {};
  if (cct_state == CCT_NOT_WHITE) {
    v.valid = true;
    strlcpy(v.why, "Not a white light", sizeof(v.why));
    return v;
  }
  if (cct_state != CCT_OK) return v;
  v.valid = true;
  v.dk    = (int)lroundf(cct_k - cfg.target_k);
  v.dduv  = cct_duv - cfg.target_duv;
  bool k_ok = abs(v.dk) <= cfg.tol_k;
  bool d_ok = fabsf(v.dduv) <= cfg.tol_duv_milli / 1000.0f + 1e-6f;
  v.pass = k_ok && d_ok;
  if (!k_ok && !d_ok)
    snprintf(v.why, sizeof(v.why), "Too %s and too %s", v.dk < 0 ? "warm" : "cool",
             v.dduv > 0 ? "green" : "pink");
  else if (!k_ok)
    snprintf(v.why, sizeof(v.why), "Too %s: %+d K", v.dk < 0 ? "warm" : "cool", v.dk);
  else if (!d_ok)
    snprintf(v.why, sizeof(v.why), "Too %s: Duv %+.3f", v.dduv > 0 ? "green" : "pink", v.dduv);
  return v;
}

// Main readout font: huge when the channels are hidden
static const lv_font_t *readout_font() {
  return cfg.hide_channels ? &cct_big_96 : CCT_FONT;
}

// "2" or "1 and 3": the sensors in a mask, for messages
static const char *sensor_list(uint8_t mask) {
  static char buf[16];
  buf[0] = 0;
  int n = __builtin_popcount(mask), k = 0;
  for (int i = 0; i < 3; i++) {
    if (!(mask & (1 << i))) continue;
    char one[8];
    snprintf(one, sizeof(one), "%s%d", k == 0 ? "" : (k == n - 1 ? " and " : ", "), i + 1);
    strlcat(buf, one, sizeof(buf));
    k++;
  }
  return buf;
}

static void set_border(lv_obj_t *o, uint32_t hex) {
  lv_color_t c = lv_color_hex(hex);
  if (lv_obj_get_style_border_color(o, 0).full != c.full) lv_obj_set_style_border_color(o, c, 0);
}

// Title-row counters (PASS / FAIL mode only)
static void update_counts_label() {
  if (!cfg.pf_mode) {
    if (!lv_obj_has_flag(lbl_counts, LV_OBJ_FLAG_HIDDEN)) lv_obj_add_flag(lbl_counts, LV_OBJ_FLAG_HIDDEN);
    return;
  }
  label_fmt(lbl_counts, "PASS/FAIL      " LV_SYMBOL_OK " %lu      " LV_SYMBOL_CLOSE " %lu",
            (unsigned long)cfg.n_pass, (unsigned long)cfg.n_fail);
  if (lv_obj_has_flag(lbl_counts, LV_OBJ_FLAG_HIDDEN)) lv_obj_clear_flag(lbl_counts, LV_OBJ_FLAG_HIDDEN);
}

// A sensor has stopped answering: say so on the right-hand card, in place of
// the result. Returns true if it did.
static bool show_sensor_failed() {
  uint8_t missing = status_missing(ch_val[STATUS_CH]);
  if (!missing || meas_state == MEAS_DONE) return false;
  if (status_ok(ch_val[STATUS_CH]) == 0) return false;      // all gone: SENSOR FAULT instead
  label_fmt(lbl_std, LV_SYMBOL_WARNING " SENSOR %s FAILED", sensor_list(missing));
  label_font(lbl_std, &lv_font_montserrat_20);
  label_color(lbl_std, 0xFF4D4D);
  label_set(lbl_std_sub, ALLOW_MISSING_SENSOR ? "Reading from the others: check its cable"
                                              : "Check its cable and connector");
  label_color(lbl_std_sub, 0xFF4D4D);
  set_border(card_std, 0xFF4D4D);
  return true;
}

// Right-hand card in PASS / FAIL mode
static void set_card_bg(lv_obj_t *o, uint32_t hex) {
  lv_color_t c = lv_color_hex(hex);
  if (lv_obj_get_style_bg_color(o, 0).full != c.full) lv_obj_set_style_bg_color(o, c, 0);
}

// Right-hand card. A LIVE verdict is an outline only; a recorded RESULT fills
// the card solid green / red, so the two can't be confused.
static void update_verdict_ui() {
  bool done = (meas_state == MEAS_DONE);
  char tgt[32];
  if (cfg.target_is_ref) snprintf(tgt, sizeof(tgt), "ref %u K", cfg.target_k);
  else                   snprintf(tgt, sizeof(tgt), "%u K +/-%u", cfg.target_k, cfg.tol_k);
  if (done) label_fmt(lbl_std_title, "RESULT #%lu   (%s)", (unsigned long)(cfg.n_pass + cfg.n_fail), tgt);
  else      label_fmt(lbl_std_title, "LIVE   target %s", tgt);
  label_color(lbl_std_title, done ? 0xFFFFFF : 0x666D84);
  label_set(lbl_cct_title, done ? "Measured CCT" : "Colour temperature (CCT)");
  if (!done) set_card_bg(card_std, 0x0C1222);

  if (meas_state == MEAS_RUNNING) {
    uint32_t left = (MEASURE_MS - min((uint32_t)MEASURE_MS, millis() - meas_start) + 999) / 1000;
    bool moved = meas_moved_ms && millis() - meas_moved_ms < 1500;   // moved in the last 1.5 s
    bool mism  = meas_mismatch_ms && millis() - meas_mismatch_ms < 1500;
    bool fail  = meas_failed_ms && millis() - meas_failed_ms < 1500;
    if (fail) {
      label_fmt(lbl_std, LV_SYMBOL_WARNING " SENSOR %s FAILED", sensor_list(meas_failed_mask));
      label_color(lbl_std, 0xFF4D4D);
      label_set(lbl_std_sub, "Can't measure: check its cable");
      label_color(lbl_std_sub, 0xFF4D4D);
      set_border(card_std, 0xFF4D4D);
      moved = true;                          // smaller font below
    } else if (mism) {
      label_set(lbl_std, LV_SYMBOL_WARNING " SENSOR MISMATCH");
      label_color(lbl_std, 0xFF4D4D);
      label_fmt(lbl_std_sub, "Sensor %s disagrees: waiting", sensor_list(meas_mismatch_mask));
      label_color(lbl_std_sub, 0xFF4D4D);
      set_border(card_std, 0xFF4D4D);
      moved = true;                          // smaller font below
    } else if (moved) {
      label_set(lbl_std, LV_SYMBOL_WARNING " HOLD STEADY");
      label_color(lbl_std, 0xFF8C00);
      label_set(lbl_std_sub, "Wand moved: starting again");
      label_color(lbl_std_sub, 0xFF8C00);
      set_border(card_std, 0xFF8C00);
    } else {
      label_set(lbl_std, "MEASURING");
      label_color(lbl_std, 0xC0A100);
      label_fmt(lbl_std_sub, "Hold steady... %lu s", (unsigned long)left);
      label_color(lbl_std_sub, 0xC0A100);
      set_border(card_std, 0xC0A100);
    }
    label_font(lbl_std, moved ? &lv_font_montserrat_20 : &lv_font_montserrat_28);
    set_border(card_cct, 0x081C36);
    return;
  }

  if (show_sensor_failed()) {                // live: a failed sensor before anything else
    set_border(card_cct, 0x081C36);
    return;
  }

  uint8_t mism = done ? 0 : status_mismatch(ch_val[STATUS_CH]);
  if (mism && cct_state == CCT_OK) {         // live: don't show a PASS from disagreeing sensors
    label_set(lbl_std, LV_SYMBOL_WARNING " CHECK SENSORS");
    label_font(lbl_std, &lv_font_montserrat_20);
    label_color(lbl_std, 0xFF4D4D);
    label_fmt(lbl_std_sub, "Sensor %s disagrees: check it", sensor_list(mism));
    label_color(lbl_std_sub, 0xFF4D4D);
    set_border(card_std, 0xFF4D4D);
    set_border(card_cct, 0x081C36);
    return;
  }

  Verdict v = get_verdict();
  if (!v.valid) {
    label_set(lbl_std, "---");
    label_font(lbl_std, &lv_font_montserrat_28);
    label_color(lbl_std, 0x788085);
    label_set(lbl_std_sub, meas_msg);
    label_color(lbl_std_sub, 0xFFA500);
    set_border(card_std, 0x081C36);
    set_border(card_cct, 0x081C36);
    return;
  }
  uint32_t col = v.pass ? 0x2ECC71 : 0xFF4D4D;
  label_set(lbl_std, v.pass ? LV_SYMBOL_OK " PASS" : LV_SYMBOL_CLOSE " FAIL");
  label_font(lbl_std, readout_font());
  if (v.pass) label_fmt(lbl_std_sub, "%+d K   Duv %+.3f", v.dk, v.dduv);
  else        label_set(lbl_std_sub, v.why);
  if (done) {                                // recorded: solid card, white text
    set_card_bg(card_std, v.pass ? 0x1E8449 : 0xB03A2E);
    label_color(lbl_std, 0xFFFFFF);
    label_color(lbl_std_sub, 0xFFFFFF);
  } else {                                   // live: outline only
    label_color(lbl_std, col);
    label_color(lbl_std_sub, col);
  }
  set_border(card_std, col);
  set_border(card_cct, col);
}

static void update_cct_ui() {
  if (cfg.pf_mode) update_verdict_ui();
  else {
    label_set(lbl_std_title, "Closest standard");
    label_color(lbl_std_title, 0x666D84);
    label_set(lbl_cct_title, "Colour temperature (CCT)");
    set_card_bg(card_std, 0x0C1222);
    set_border(card_std, 0x081C36);
    set_border(card_cct, 0x081C36);
  }

  if (cct_state != CCT_OK) {
    const char *msg = "---", *sub = "";
    uint32_t col = 0x788085;
    switch (cct_state) {
      case CCT_TOO_DARK:  msg = "TOO DARK";  sub = "Move the light closer to the wand";    col = 0xC0A100; break;
      case CCT_SATURATED: msg = "SATURATED"; sub = "Too bright: move the light away";      col = 0xFF4D4D; break;
      case CCT_NOT_WHITE: msg = "NOT WHITE"; sub = "No valid CCT for this colour of light"; col = 0xFF4D4D; break;
      case CCT_SENSOR_FAULT: msg = "SENSOR FAULT"; sub = "Check the sensor cables in the wand"; col = 0xFF4D4D; break;
      default: break;
    }
    label_set(lbl_cct, msg);
    label_font(lbl_cct, &lv_font_montserrat_28);
    label_color(lbl_cct, col);
    label_set(lbl_cct_sub, sub);
    label_color(lbl_cct_sub, 0x788085);
    if (!cfg.pf_mode && !show_sensor_failed()) {
      label_set(lbl_std, "---");
      label_font(lbl_std, &lv_font_montserrat_28);
      label_color(lbl_std, 0x788085);
      label_set(lbl_std_sub, "");
    }
    return;
  }

  // CCT, rounded to 10 K (more digits than the accuracy just flicker)
  int k = (int)lroundf(cct_k / 10.0f) * 10;
  label_fmt(lbl_cct, "%d K", k);
  label_font(lbl_cct, readout_font());
  label_color(lbl_cct, 0xFFD700);

  // Duv and tint
  char duv_buf[16];
  snprintf(duv_buf, sizeof(duv_buf), "%+.4f", cct_duv);
  if (cct_duv > DUV_TINT_LIMIT) {
    label_fmt(lbl_cct_sub, "Duv %s   GREEN TINT", duv_buf);
    label_color(lbl_cct_sub, 0x7CE000);
  } else if (cct_duv < -DUV_TINT_LIMIT) {
    label_fmt(lbl_cct_sub, "Duv %s   PINK TINT", duv_buf);
    label_color(lbl_cct_sub, 0xFF7AC8);
  } else {
    label_fmt(lbl_cct_sub, "Duv %s", duv_buf);
    label_color(lbl_cct_sub, 0x788085);
  }

  if (cfg.pf_mode) return;                  // right card shows PASS / FAIL instead
  if (show_sensor_failed()) return;

  // Closest production CCT
  uint16_t s = closest_std(cct_k);
  int diff = (int)lroundf(cct_k - s);
  bool in_tol = abs(diff) <= cfg.tol_k;
  label_fmt(lbl_std, "%u K", s);
  label_font(lbl_std, cfg.hide_channels ? &cct_big_96 : &lv_font_montserrat_28);
  label_color(lbl_std, in_tol ? 0x64FFDA : 0xFFA500);
  label_fmt(lbl_std_sub, "%+d K   %s", diff, in_tol ? "within tolerance" : "outside tolerance");
  label_color(lbl_std_sub, in_tol ? 0x64FFDA : 0xFFA500);
}


// ═════════════════════════════════════════════════════════════════════════════
//  LVGL glue
// ═════════════════════════════════════════════════════════════════════════════

static void disp_flush(lv_disp_drv_t *drv, const lv_area_t *area, lv_color_t *px) {
  if (display_ok) {
    board->getLCD()->drawBitmap(area->x1, area->y1,
                                lv_area_get_width(area), lv_area_get_height(area),
                                (const uint8_t *)px);
  }
  lv_disp_flush_ready(drv);
}

static void touch_read(lv_indev_drv_t *drv, lv_indev_data_t *data) {
  Touch *tp = board->getTouch();
  TouchPoint p;
  if (tp && tp->readPoints(&p, 1, 0) > 0) {
    data->point.x = p.x;
    data->point.y = p.y;
    data->state   = LV_INDEV_STATE_PRESSED;
  } else {
    data->state   = LV_INDEV_STATE_RELEASED;
  }
}


// ═════════════════════════════════════════════════════════════════════════════
//  Spectrum chart
// ═════════════════════════════════════════════════════════════════════════════

static uint32_t nice_full_scale(uint32_t peak) {
  static const uint32_t steps[] = {100, 200, 500, 1000, 2000, 5000,
                                   10000, 20000, 50000, 100000};
  for (uint32_t s : steps) if (s >= peak) return s;
  return 100000;
}

static void chart_draw_cb(lv_event_t *e) {
  lv_event_code_t code = lv_event_get_code(e);
  lv_obj_draw_part_dsc_t *dsc = lv_event_get_draw_part_dsc(e);

  if (code == LV_EVENT_DRAW_PART_BEGIN && dsc->part == LV_PART_TICKS && dsc->text) {
    if (dsc->id == LV_CHART_AXIS_PRIMARY_X) {
      if (dsc->value >= 0 && dsc->value < (int32_t)chart_n) {
        const Channel &c = CH[chart_map[dsc->value]];
        if (c.nm) lv_snprintf(dsc->text, dsc->text_length, "%s\n%unm", c.name, c.nm);
        else      lv_snprintf(dsc->text, dsc->text_length, "%s", c.name);
        dsc->label_dsc->align = LV_TEXT_ALIGN_CENTER;
      }
    } else if (dsc->id == LV_CHART_AXIS_PRIMARY_Y) {
      if (normalise) {
        lv_snprintf(dsc->text, dsc->text_length, "%d%%", (int)(dsc->value / 10));
      } else {
        uint32_t counts = (uint32_t)dsc->value * y_full / CHART_RANGE;
        lv_snprintf(dsc->text, dsc->text_length, "%lu", (unsigned long)counts);
      }
    }
    return;
  }

  if (dsc->part != LV_PART_ITEMS || dsc->type != LV_CHART_DRAW_PART_BAR) return;
  if (dsc->id >= chart_n) return;
  const uint8_t ci = chart_map[dsc->id];

  if (code == LV_EVENT_DRAW_PART_BEGIN) {
    dsc->rect_dsc->bg_color = lv_color_hex(CH[ci].colour);
    if (!link_ok && !hold) dsc->rect_dsc->bg_opa = LV_OPA_30;
    return;
  }

  if (code == LV_EVENT_DRAW_PART_END && have_data && dsc->draw_area) {
    char buf[12];
    if (normalise) lv_snprintf(buf, sizeof(buf), "%d%%", (int)(dsc->value / 10));
    else           lv_snprintf(buf, sizeof(buf), "%u", ch_val[ci]);

    lv_draw_label_dsc_t ld;
    lv_draw_label_dsc_init(&ld);
    ld.font  = &lv_font_montserrat_14;
    ld.color = (ch_val[ci] >= SATURATION_COUNTS) ? lv_color_hex(0xFF4D4D)
                                                 : lv_color_hex(0xD8DCE6);
    lv_point_t sz;
    lv_txt_get_size(&sz, buf, ld.font, 0, 0, LV_COORD_MAX, LV_TEXT_FLAG_NONE);
    lv_area_t a;
    a.x1 = dsc->draw_area->x1 + (lv_area_get_width(dsc->draw_area) - sz.x) / 2;
    a.x2 = a.x1 + sz.x - 1;
    a.y2 = dsc->draw_area->y1 - 4;
    a.y1 = a.y2 - sz.y + 1;
    lv_draw_label(dsc->draw_ctx, &ld, &a, buf, NULL);
  }
}

static void replot() {
  uint32_t peak = 0;
  for (int k = 0; k < chart_n; k++) peak = max(peak, (uint32_t)ch_val[chart_map[k]]);
  for (int k = 0; k < chart_n; k++) {
    uint32_t v = ch_val[chart_map[k]];
    uint32_t y = normalise ? (peak ? v * CHART_RANGE / peak : 0)
                           : v * CHART_RANGE / y_full;
    if (y > CHART_RANGE) y = CHART_RANGE;
    lv_chart_set_value_by_id(chart, ser, k, (lv_coord_t)y);
  }
  lv_chart_refresh(chart);
}

static void autoscale(uint32_t now) {
  uint32_t peak = 0;
  for (int k = 0; k < chart_n; k++) peak = max(peak, (uint32_t)ch_val[chart_map[k]]);
  uint32_t want = nice_full_scale(peak);
  if (want > y_full) {
    y_full = want;
    shrink_since = 0;
  } else if (want < y_full) {
    if (shrink_since == 0) shrink_since = now;
    else if (now - shrink_since >= AUTOSCALE_SHRINK_MS) { y_full = want; shrink_since = 0; }
  } else {
    shrink_since = 0;
  }
}

// Info line above the chart: dominant band, Clear, other off-chart channels
static void update_info() {
  char buf[128];
  int n = 0;
  int best = -1;
  for (int i = 0; i < NUM_CH; i++) {
    if (CH[i].nm == 0 || CH[i].nm > 750) continue;
    if (best < 0 || ch_val[i] > ch_val[best]) best = i;
  }
  if (best >= 0 && ch_val[best] > 0)
    n += snprintf(buf + n, sizeof(buf) - n, "Peak %s %unm", CH[best].name, CH[best].nm);
  for (int i = 0; i < NUM_CH && n < (int)sizeof(buf) - 24; i++) {
    if (CH[i].on_chart || i == STATUS_CH) continue;
    n += snprintf(buf + n, sizeof(buf) - n, "    %s %u", CH[i].name, ch_val[i]);
  }
  uint16_t st = ch_val[STATUS_CH];
  if (status_valid(st))
    n += snprintf(buf + n, sizeof(buf) - n, "    Gain %s    Sensors %d/%d", GAIN_NAME[status_gain(st)],
                  __builtin_popcount(status_ok(st)), __builtin_popcount(status_fitted(st)));
  label_set(lbl_info, buf);

  char sat[64] = "";
  for (int i = 0; i < NUM_CH; i++) {
    if (ch_val[i] >= SATURATION_COUNTS) {
      if (sat[0]) strlcat(sat, ", ", sizeof(sat));
      strlcat(sat, CH[i].name, sizeof(sat));
    }
  }
  if (sat[0] && !cfg.hide_channels) {
    label_fmt(lbl_warn, LV_SYMBOL_WARNING " SATURATED: %s", sat);
    lv_obj_clear_flag(lbl_warn, LV_OBJ_FLAG_HIDDEN);
  } else {
    lv_obj_add_flag(lbl_warn, LV_OBJ_FLAG_HIDDEN);
  }
}


// ═════════════════════════════════════════════════════════════════════════════
//  Buttons
// ═════════════════════════════════════════════════════════════════════════════

static void style_button(lv_obj_t *btn, lv_obj_t *lbl, const char *text, bool active) {
  label_set(lbl, text);
  lv_obj_set_style_bg_color(btn, lv_color_hex(active ? 0xC08A00 : 0x1B2A4A), 0);
}

static void style_button_hex(lv_obj_t *btn, lv_obj_t *lbl, const char *text, uint32_t hex) {
  label_set(lbl, text);
  lv_obj_set_style_bg_color(btn, lv_color_hex(hex), 0);
}

// HOLD / RESUME in live mode; MEASURE / MEASURE NEXT in PASS / FAIL mode
static void refresh_hold_button() {
  if (!cfg.pf_mode) {
    style_button(btn_hold, lbl_hold, hold ? "RESUME" : "HOLD", hold);
    return;
  }
  bool big = cfg.hide_channels;               // big button: text on two lines
  switch (meas_state) {
    case MEAS_IDLE:
      style_button_hex(btn_hold, lbl_hold, big ? LV_SYMBOL_PLAY "\nMEASURE" : LV_SYMBOL_PLAY "  MEASURE", 0x1F7A4D);
      break;
    case MEAS_RUNNING:
      style_button_hex(btn_hold, lbl_hold, big ? "MEASURING\n..." : "MEASURING...", 0xC08A00);
      break;
    case MEAS_DONE:
      style_button_hex(btn_hold, lbl_hold, big ? "MEASURE\nNEXT" : "MEASURE NEXT", 0x1F7A4D);
      break;
  }
}

// Start (or restart) the 3 s averaging window
static void restart_window() {
  meas_start = millis();
  meas_n     = 0;
  meas_xyz[0] = meas_xyz[1] = meas_xyz[2] = 0;
}

static void start_measure() {
  meas_state    = MEAS_RUNNING;
  meas_first_ms = millis();
  meas_moved_ms = 0;
  meas_mismatch_ms = 0;
  meas_failed_ms = 0;
  restart_window();
  meas_msg   = "";
  hold       = false;
  refresh_hold_button();
  update_cct_ui();
}

// Each reading during MEASURE: add it to the average if it matches the first
// one of this try, otherwise the wand moved: start the 3 s again.
static void measure_add(const double xyz[3], bool valid, uint8_t mismatch, uint8_t missing) {
  if (missing && !ALLOW_MISSING_SENSOR) {    // a sensor has failed: never record that
    meas_failed_ms   = millis();
    meas_failed_mask = missing;
    restart_window();
    return;
  }
  if (mismatch) {                            // a sensor disagrees: never record that
    meas_mismatch_ms   = millis();
    meas_mismatch_mask = mismatch;
    restart_window();
    return;
  }
  double T = 0, d = 0;
  bool moved = !valid || !xyz_to_cct(xyz, &T, &d);
  if (!moved && meas_n > 0) {
    moved = fabs(T - meas_T0) > fmax((double)STEADY_CCT_K, meas_T0 * STEADY_CCT_PCT / 100.0) ||
            fabs(d - meas_duv0) > STEADY_DUV ||
            (meas_Y0 > 0 && fabs(xyz[1] / meas_Y0 - 1.0) > STEADY_BRIGHT_PCT / 100.0);
  }
  if (moved) {
    meas_moved_ms = millis();
    restart_window();
    return;
  }
  if (meas_n == 0) { meas_T0 = T; meas_duv0 = d; meas_Y0 = xyz[1]; }
  for (int r = 0; r < 3; r++) meas_xyz[r] += xyz[r];
  meas_n++;
}

// No steady 3 s in MEASURE_GIVE_UP_MS: stop without recording anything
static void give_up_measure() {
  meas_state = MEAS_IDLE;
  if (meas_failed_ms && millis() - meas_failed_ms < 3000) {
    static char msg[48];
    snprintf(msg, sizeof(msg), "Sensor %s failed: check its cable", sensor_list(meas_failed_mask));
    meas_msg = msg;
    refresh_hold_button();
    update_cct_ui();
    Serial.printf("MEASURE abandoned: sensor %s not answering\n", sensor_list(meas_failed_mask));
    return;
  }
  if (meas_mismatch_ms && millis() - meas_mismatch_ms < 3000) {
    static char msg[48];
    snprintf(msg, sizeof(msg), "Sensor %s disagrees: check it", sensor_list(meas_mismatch_mask));
    meas_msg = msg;
    refresh_hold_button();
    update_cct_ui();
    Serial.printf("MEASURE abandoned: sensor %s mismatch\n", sensor_list(meas_mismatch_mask));
    return;
  }
  meas_msg   = (link_ok && cct_state == CCT_OK) ? "Not steady: hold the wand still, try again"
                                                 : "No reading: check the wand and light";
  refresh_hold_button();
  update_cct_ui();
  Serial.println("MEASURE abandoned: reading never steady for 3 s");
}

// End of a MEASURE: average, judge, count, freeze the screen
static void finish_measure() {
  if (meas_n == 0) {
    meas_state = MEAS_IDLE;
    meas_msg   = "No reading: check the wand and light";
    refresh_hold_button();
    update_cct_ui();
    return;
  }
  double avg[3];
  for (int r = 0; r < 3; r++) avg[r] = meas_xyz[r] / meas_n;
  double T = 0, duv = 0;
  bool ok = xyz_to_cct(avg, &T, &duv);
  cct_raw = (float)T;
  duv_raw = (float)duv;
  cct_duv = (float)duv;
  if (!ok || T < CCT_MIN_K || T > CCT_MAX_K || fabs(duv) > DUV_WHITE_LIMIT) {
    cct_state = CCT_NOT_WHITE;
  } else {
    calibrate(cct_raw, duv_raw, &cct_k, &cct_duv);
    cct_state = CCT_OK;
  }
  meas_ref_T   = T;
  meas_ref_Y   = avg[1];
  meas_ref_duv = duv;
  change_count = 0;

  Verdict v = get_verdict();
  if (v.pass) cfg.n_pass++; else cfg.n_fail++;
  cfg_save();
  // CSV: number, result, CCT, Duv, raw CCT, raw Duv (for calibration), target, reason, wand
  Serial.printf("MEASURE,%lu,%s,%.0f,%+.4f,raw_cct,%.0f,raw_duv,%+.4f,%u,%s,wand,%s\n",
                (unsigned long)(cfg.n_pass + cfg.n_fail), v.pass ? "PASS" : "FAIL",
                cct_state == CCT_OK ? cct_k : 0.0f, cct_duv, cct_raw, duv_raw,
                cfg.target_k, v.pass ? "" : v.why, cur_wand == SPARE_WAND ? "spare" : "1");

  meas_state = MEAS_DONE;
  hold       = true;                         // freeze until the light changes or MEASURE NEXT
  refresh_hold_button();
  update_cct_ui();
  update_counts_label();
}

// Drop a shown RESULT and go back to live readings (the fitting has changed)
static void release_result(const char *why) {
  if (meas_state != MEAS_DONE) return;
  meas_state = MEAS_IDLE;
  hold       = false;
  xyz_count  = 0;
  refresh_hold_button();
  update_cct_ui();
  Serial.printf("Result cleared: %s\n", why);
}

// While a RESULT is shown: does this packet look like a different light?
// (wand lifted / too dark, saturated, CCT, tint or brightness clearly different)
static void check_result_still_valid(const uint16_t ch[NUM_CH]) {
  uint16_t peak = 0;
  for (int i = 0; i < 8; i++) peak = max(peak, ch[i]);
  bool changed = false;
  if (peak < MIN_SIGNAL_COUNTS || peak >= SATURATION_COUNTS) {
    changed = true;
  } else {
    float f[8];
    for (int i = 0; i < 8; i++) f[i] = ch[i];
    double xyz[3], T = 0, d = 0;
    counts_to_xyz(f, xyz);
    if (!xyz_to_cct(xyz, &T, &d)) changed = true;
    else if (fabs(T - meas_ref_T) > fmax(100.0, 0.03 * meas_ref_T)) changed = true;
    else if (fabs(d - meas_ref_duv) > 0.003) changed = true;             // different tint
    else if (meas_ref_Y > 0 && fabs(xyz[1] / meas_ref_Y - 1.0) > 0.30) changed = true;
  }
  change_count = changed ? change_count + 1 : 0;
  if (change_count >= 2) release_result("different light under the wand");   // 2 in a row = real
}

static void hold_cb(lv_event_t *e) {
  if (cfg.pf_mode) {
    if (meas_state == MEAS_IDLE || meas_state == MEAS_DONE) {
      xyz_count = 0;                         // don't average with the last fitting
      start_measure();                       // MEASURE / MEASURE NEXT: one tap
    }
    return;
  }
  hold = !hold;
  refresh_hold_button();
  lv_obj_invalidate(chart);
}

// Switch between live and PASS / FAIL mode (from Settings)
static void apply_mode() {
  if (dd_main) {
    if (cfg.pf_mode) lv_obj_clear_flag(dd_main, LV_OBJ_FLAG_HIDDEN);
    else             lv_obj_add_flag(dd_main, LV_OBJ_FLAG_HIDDEN);
  }
  meas_state = MEAS_IDLE;
  meas_msg   = "";
  hold       = false;
  refresh_hold_button();
  update_counts_label();
  update_cct_ui();
}

static void scale_cb(lv_event_t *e) {
  normalise = !normalise;
  style_button(btn_scale, lbl_scale, normalise ? "% OF PEAK" : "COUNTS", normalise);
  replot();
}


// ═════════════════════════════════════════════════════════════════════════════
//  Build UI  (800 x 480)
// ═════════════════════════════════════════════════════════════════════════════

// ─── Short message over the info line, hides itself after 3 s ───────────────
static void show_toast(const char *msg) {
  label_set(lbl_toast, msg);
  lv_obj_clear_flag(lbl_toast, LV_OBJ_FLAG_HIDDEN);
  lv_obj_move_foreground(lbl_toast);
  restack();
  toast_until = millis() + 3000;
  if (toast_until == 0) toast_until = 1;
}

// ─── Target picker under COUNTS ──────────────────────────────────────────────
// Options: the standard CCTs, the saved reference (if any), "Use current reading"
static char dd_main_text[24];             // lv_dropdown_set_text keeps this pointer

static void refresh_target_dd() {
  char opts[200] = "";
  for (int i = 0; i < N_STD; i++) {
    char one[16];
    snprintf(one, sizeof(one), "%s%u K", i ? "\n" : "", STD_CCTS[i]);
    strlcat(opts, one, sizeof(opts));
  }
  int sel = 1;                                          // 3000 K
  if (cfg.target_is_ref) {
    char one[24];
    snprintf(one, sizeof(one), "\nRef %u K", cfg.target_k);
    strlcat(opts, one, sizeof(opts));
    sel = N_STD;
  } else {
    for (int i = 0; i < N_STD; i++) if (STD_CCTS[i] == cfg.target_k) sel = i;
  }
  strlcat(opts, "\n" LV_SYMBOL_DOWNLOAD " Use current reading", sizeof(opts));
  lv_dropdown_set_options(dd_main, opts);
  lv_dropdown_set_selected(dd_main, sel);
  if (cfg.target_is_ref) snprintf(dd_main_text, sizeof(dd_main_text), "Ref %u K", cfg.target_k);
  else                   snprintf(dd_main_text, sizeof(dd_main_text), "Target %u K", cfg.target_k);
  lv_dropdown_set_text(dd_main, dd_main_text);
}

static void target_main_cb(lv_event_t *e) {
  int i = lv_dropdown_get_selected(dd_main);
  int last = lv_dropdown_get_option_cnt(dd_main) - 1;
  if (i < N_STD) {                                      // a standard CCT
    cfg.target_k      = STD_CCTS[i];
    cfg.target_duv    = 0;
    cfg.target_is_ref = 0;
  } else if (i == last) {                               // copy the fitting under the wand
    if (!link_ok || cct_state != CCT_OK) {
      show_toast("No valid reading: put the wand on the reference fitting first");
    } else if (!reading_steady()) {
      show_toast("Reading still changing: hold the wand steady and try again");
    } else {
      cfg.target_k      = (uint16_t)lroundf(cct_k);
      cfg.target_duv    = cct_duv;
      cfg.target_is_ref = 1;
      char msg[64];
      snprintf(msg, sizeof(msg), "Reference set: %u K, Duv %+.4f", cfg.target_k, cfg.target_duv);
      show_toast(msg);
    }
  }
  cfg_save();
  refresh_target_dd();
  update_cct_ui();
}

// ─── Show / hide the light channels (spectrum chart) ────────────────────────
// Hidden: the CCT and result cards grow to fill the screen with big digits.
static void show_obj(lv_obj_t *o, bool show) {
  if (show) lv_obj_clear_flag(o, LV_OBJ_FLAG_HIDDEN);
  else      lv_obj_add_flag(o, LV_OBJ_FLAG_HIDDEN);
}

static void apply_channels_layout() {
  bool hide = cfg.hide_channels;
  show_obj(chart, !hide);
  show_obj(lbl_info, !hide);
  if (hide) lv_obj_add_flag(lbl_warn, LV_OBJ_FLAG_HIDDEN);
  if (hide) {
    // Cards on the left, big buttons in a wider column on the right
    lv_obj_set_pos(card_cct, 20, 44);   lv_obj_set_size(card_cct, 540, 206);
    lv_obj_set_pos(card_std, 20, 258);  lv_obj_set_size(card_std, 540, 202);
    lv_obj_set_pos(btn_hold, 574, 44);  lv_obj_set_size(btn_hold, 206, 206);   // MEASURE / HOLD
    lv_obj_set_pos(dd_main,  574, 258); lv_obj_set_size(dd_main,  206, 90);    // Target
    lv_obj_set_pos(btn_chan, 574, 370); lv_obj_set_size(btn_chan, 206, 90);    // Show channels
    show_obj(btn_scale, false);         // COUNTS / % only applies to the chart
  } else {
    lv_obj_set_pos(card_cct, 20, 44);   lv_obj_set_size(card_cct, 340, 120);
    lv_obj_set_pos(card_std, 372, 44);  lv_obj_set_size(card_std, 246, 120);
    lv_obj_set_pos(btn_hold, 630, 44);  lv_obj_set_size(btn_hold, 150, 38);
    lv_obj_set_pos(dd_main,  630, 126); lv_obj_set_size(dd_main,  150, 38);
    lv_obj_set_pos(btn_chan, 630, 170); lv_obj_set_size(btn_chan, 150, 30);
    show_obj(btn_scale, true);
  }
  label_font(lbl_hold, hide ? &lv_font_montserrat_28 : &lv_font_montserrat_16);
  lv_obj_set_style_text_align(lbl_hold, LV_TEXT_ALIGN_CENTER, 0);
  lv_obj_set_style_text_font(dd_main, hide ? &lv_font_montserrat_20 : &lv_font_montserrat_14, 0);
  lv_obj_set_style_pad_ver(dd_main, hide ? 33 : 10, 0);
  label_font(lbl_chan, hide ? &lv_font_montserrat_20 : &lv_font_montserrat_14);
  lv_obj_set_style_text_align(lbl_chan, LV_TEXT_ALIGN_CENTER, 0);
  const lv_font_t *sub = hide ? &lv_font_montserrat_20 : &lv_font_montserrat_14;
  label_font(lbl_cct_sub, sub);                 // Duv / tint line
  label_font(lbl_std_sub, sub);                 // PASS / FAIL reason
  label_set(lbl_chan, hide ? LV_SYMBOL_DOWN "\nSHOW CHANNELS" : LV_SYMBOL_UP " HIDE CHANNELS");
  refresh_hold_button();
  if (!lv_obj_has_flag(lbl_overlay, LV_OBJ_FLAG_HIDDEN))
    lv_obj_align_to(lbl_overlay, hide ? card_std : chart, LV_ALIGN_CENTER, 0, 0);
  update_cct_ui();
  update_info();
}

static void chan_cb(lv_event_t *e) {
  cfg.hide_channels = !cfg.hide_channels;
  cfg_save();
  apply_channels_layout();
}

static lv_obj_t *make_card(lv_obj_t *parent, int x, int y, int w, int h, const char *title) {
  lv_obj_t *card = lv_obj_create(parent);
  lv_obj_set_pos(card, x, y);
  lv_obj_set_size(card, w, h);
  lv_obj_set_style_bg_color(card, lv_color_hex(0x0C1222), 0);
  lv_obj_set_style_border_color(card, lv_color_hex(0x081C36), 0);
  lv_obj_set_style_border_width(card, 2, 0);
  lv_obj_set_style_pad_all(card, 8, 0);
  lv_obj_clear_flag(card, LV_OBJ_FLAG_SCROLLABLE);

  lv_obj_t *t = lv_label_create(card);
  label_set(t, title);
  label_color(t, 0x666D84);
  label_font(t, &lv_font_montserrat_16);
  lv_obj_align(t, LV_ALIGN_TOP_LEFT, 0, 0);
  return card;
}

static lv_obj_t *make_label(lv_obj_t *parent, const lv_font_t *font, uint32_t colour) {
  lv_obj_t *l = lv_label_create(parent);
  label_font(l, font);
  label_color(l, colour);
  label_set(l, "");
  return l;
}

static lv_obj_t *make_button(lv_obj_t *parent, int x, int y, lv_event_cb_t cb, lv_obj_t **lbl_out) {
  lv_obj_t *btn = lv_btn_create(parent);
  lv_obj_set_pos(btn, x, y);
  lv_obj_set_size(btn, 150, 54);
  lv_obj_set_style_radius(btn, 8, 0);
  lv_obj_add_event_cb(btn, cb, LV_EVENT_CLICKED, NULL);
  *lbl_out = lv_label_create(btn);
  lv_obj_set_style_text_font(*lbl_out, &lv_font_montserrat_16, 0);
  lv_obj_center(*lbl_out);
  return btn;
}

static void build_ui() {
  lv_obj_t *scr = lv_scr_act();
  lv_obj_set_style_bg_color(scr, lv_color_hex(0x181818), 0);
  lv_obj_clear_flag(scr, LV_OBJ_FLAG_SCROLLABLE);

  // ── Title row ─────────────────────────────────────────────────────────────
  lv_obj_t *title = make_label(scr, &lv_font_montserrat_20, 0xA8A8A8);
  label_set(title, "CCT Tester");
  lv_obj_set_pos(title, 20, 10);

  lbl_counts = make_label(scr, &lv_font_montserrat_16, 0xD8DCE6);
  lv_obj_set_pos(lbl_counts, 170, 12);
  lv_obj_add_flag(lbl_counts, LV_OBJ_FLAG_HIDDEN);

  lbl_link = make_label(scr, &lv_font_montserrat_14, 0xC0A100);
  label_set(lbl_link, "WAITING FOR WAND");
  lv_obj_set_width(lbl_link, 215);                        // fixed width: never runs into the counters
  lv_label_set_long_mode(lbl_link, LV_LABEL_LONG_CLIP);
  lv_obj_set_style_text_align(lbl_link, LV_TEXT_ALIGN_RIGHT, 0);
  lv_obj_align(lbl_link, LV_ALIGN_TOP_RIGHT, -206, 14);

  // Switch wand button, left of the gear: wakes the other wand and puts this
  // one to sleep (the display sends both messages)
  btn_switch_main = lv_btn_create(scr);
  lv_obj_set_size(btn_switch_main, 128, 34);
  lv_obj_align(btn_switch_main, LV_ALIGN_TOP_RIGHT, -70, 5);
  lv_obj_set_style_radius(btn_switch_main, 8, 0);
  lv_obj_set_style_bg_color(btn_switch_main, lv_color_hex(0x1B2A4A), 0);
  lv_obj_set_ext_click_area(btn_switch_main, 6);
  lv_obj_add_event_cb(btn_switch_main, switch_wand_cb, LV_EVENT_CLICKED, NULL);
  lbl_switch_main = make_label(btn_switch_main, &lv_font_montserrat_14, 0xD8DCE6);
  label_set(lbl_switch_main, LV_SYMBOL_SHUFFLE "  SPARE WAND");
  lv_obj_center(lbl_switch_main);

  // Settings (gear) button, top-right corner
  btn_gear = lv_btn_create(scr);
  lv_obj_set_size(btn_gear, 48, 34);
  lv_obj_align(btn_gear, LV_ALIGN_TOP_RIGHT, -12, 5);
  lv_obj_set_style_radius(btn_gear, 8, 0);
  lv_obj_set_style_bg_color(btn_gear, lv_color_hex(0x1B2A4A), 0);
  lv_obj_set_ext_click_area(btn_gear, 10);
  lv_obj_add_event_cb(btn_gear, [](lv_event_t *e) { open_settings(); }, LV_EVENT_CLICKED, NULL);
  lv_obj_t *gl = make_label(btn_gear, &lv_font_montserrat_20, 0xD8DCE6);
  label_set(gl, LV_SYMBOL_SETTINGS);
  lv_obj_center(gl);

  // ── CCT card (main reading) ───────────────────────────────────────────────
  lv_obj_t *cc = make_card(scr, 20, 44, 340, 120, "Colour temperature (CCT)");
  card_cct = cc;
  lbl_cct_title = lv_obj_get_child(cc, 0);
  lbl_cct = make_label(cc, &lv_font_montserrat_28, 0x788085);
  label_set(lbl_cct, "---");
  lv_obj_align(lbl_cct, LV_ALIGN_LEFT_MID, 0, 2);
  lbl_cct_sub = make_label(cc, &lv_font_montserrat_14, 0x788085);
  lv_obj_align(lbl_cct_sub, LV_ALIGN_BOTTOM_LEFT, 0, 0);

  // ── Closest standard card ─────────────────────────────────────────────────
  lv_obj_t *sc = make_card(scr, 372, 44, 246, 120, "Closest standard");
  card_std = sc;
  lbl_std_title = lv_obj_get_child(sc, 0);
  lbl_std = make_label(sc, &lv_font_montserrat_28, 0x788085);
  label_set(lbl_std, "---");
  lv_obj_align(lbl_std, LV_ALIGN_LEFT_MID, 0, 2);
  lbl_std_sub = make_label(sc, &lv_font_montserrat_14, 0x788085);
  lv_obj_align(lbl_std_sub, LV_ALIGN_BOTTOM_LEFT, 0, 0);

  // ── Buttons ───────────────────────────────────────────────────────────────
  btn_hold  = make_button(scr, 630, 44,  hold_cb,  &lbl_hold);
  btn_scale = make_button(scr, 630, 85,  scale_cb, &lbl_scale);
  lv_obj_set_height(btn_hold,  38);
  lv_obj_set_height(btn_scale, 38);

  // Target picker, under COUNTS (PASS / FAIL mode only)
  dd_main = lv_dropdown_create(scr);
  lv_obj_set_pos(dd_main, 630, 126);
  lv_obj_set_size(dd_main, 150, 38);
  lv_obj_set_style_radius(dd_main, 8, 0);
  lv_obj_set_style_bg_color(dd_main, lv_color_hex(0x1B2A4A), 0);
  lv_obj_set_style_border_width(dd_main, 0, 0);
  lv_obj_set_style_text_color(dd_main, lv_color_hex(0xFFD700), 0);
  lv_obj_set_style_text_font(dd_main, &lv_font_montserrat_14, 0);
  lv_obj_set_style_pad_ver(dd_main, 10, 0);
  lv_obj_set_style_pad_left(dd_main, 10, 0);
  lv_obj_set_style_pad_right(dd_main, 8, 0);
  lv_dropdown_set_dir(dd_main, LV_DIR_LEFT);           // list opens over the chart, not off-screen
  lv_dropdown_set_symbol(dd_main, LV_SYMBOL_LEFT);
  lv_obj_t *dl = lv_dropdown_get_list(dd_main);
  lv_obj_set_width(dl, 240);
  lv_obj_set_style_text_font(dl, &lv_font_montserrat_20, 0);
  lv_obj_set_style_max_height(dl, SCREEN_H - 140, 0);
  lv_obj_add_event_cb(dd_main, target_main_cb, LV_EVENT_VALUE_CHANGED, NULL);
  refresh_target_dd();
  if (!cfg.pf_mode) lv_obj_add_flag(dd_main, LV_OBJ_FLAG_HIDDEN);

  // Show / hide the light channels
  btn_chan = lv_btn_create(scr);
  lv_obj_set_pos(btn_chan, 630, 170);
  lv_obj_set_size(btn_chan, 150, 30);
  lv_obj_set_style_radius(btn_chan, 8, 0);
  lv_obj_set_style_bg_color(btn_chan, lv_color_hex(0x1B2A4A), 0);
  lv_obj_set_ext_click_area(btn_chan, 6);
  lv_obj_add_event_cb(btn_chan, chan_cb, LV_EVENT_CLICKED, NULL);
  lbl_chan = make_label(btn_chan, &lv_font_montserrat_14, 0xD8DCE6);
  lv_obj_center(lbl_chan);
  refresh_hold_button();
  style_button(btn_scale, lbl_scale, "COUNTS", false);

  // ── Info line ─────────────────────────────────────────────────────────────
  lbl_info = make_label(scr, &lv_font_montserrat_14, 0x9AA3B5);
  lv_obj_set_pos(lbl_info, 20, 176);
  lbl_warn = make_label(scr, &lv_font_montserrat_14, 0xFF4D4D);
  lv_obj_align(lbl_warn, LV_ALIGN_TOP_RIGHT, -190, 176);
  lv_obj_add_flag(lbl_warn, LV_OBJ_FLAG_HIDDEN);

  // ── Spectrum chart ────────────────────────────────────────────────────────
  chart_n = 0;
  for (int i = 0; i < NUM_CH; i++) if (CH[i].on_chart) chart_map[chart_n++] = i;

  chart = lv_chart_create(scr);
  lv_obj_set_pos(chart, 85, 200);
  lv_obj_set_size(chart, SCREEN_W - 85 - 20, 228);
  lv_obj_clear_flag(chart, LV_OBJ_FLAG_SCROLLABLE);
  lv_obj_set_style_bg_color(chart, lv_color_hex(0x0C1222), 0);
  lv_obj_set_style_border_color(chart, lv_color_hex(0x081C36), 0);
  lv_obj_set_style_border_width(chart, 2, 0);
  lv_obj_set_style_radius(chart, 6, 0);
  lv_obj_set_style_pad_top(chart, 24, 0);
  lv_obj_set_style_pad_bottom(chart, 0, 0);
  lv_obj_set_style_pad_hor(chart, 10, 0);
  lv_obj_set_style_pad_column(chart, 16, 0);
  lv_obj_set_style_line_color(chart, lv_color_hex(0x1E2A44), 0);
  lv_obj_set_style_radius(chart, 4, LV_PART_ITEMS);
  lv_obj_set_style_text_color(chart, lv_color_hex(0x9AA3B5), LV_PART_TICKS);
  lv_obj_set_style_text_font(chart, &lv_font_montserrat_14, LV_PART_TICKS);
  lv_obj_set_style_line_color(chart, lv_color_hex(0x3A4660), LV_PART_TICKS);

  lv_chart_set_type(chart, LV_CHART_TYPE_BAR);
  lv_chart_set_point_count(chart, chart_n);
  lv_chart_set_range(chart, LV_CHART_AXIS_PRIMARY_Y, 0, CHART_RANGE);
  lv_chart_set_div_line_count(chart, 6, 0);
  lv_chart_set_axis_tick(chart, LV_CHART_AXIS_PRIMARY_X, 0, 0, chart_n, 1, true, 50);
  lv_chart_set_axis_tick(chart, LV_CHART_AXIS_PRIMARY_Y, 6, 3, 6, 2, true, 70);

  ser = lv_chart_add_series(chart, lv_color_hex(0x009DFF), LV_CHART_AXIS_PRIMARY_Y);
  lv_obj_add_event_cb(chart, chart_draw_cb, LV_EVENT_DRAW_PART_BEGIN, NULL);
  lv_obj_add_event_cb(chart, chart_draw_cb, LV_EVENT_DRAW_PART_END, NULL);

  lbl_overlay = make_label(scr, &lv_font_montserrat_20, 0xC0A100);
  lv_obj_set_style_text_align(lbl_overlay, LV_TEXT_ALIGN_CENTER, 0);
  label_set(lbl_overlay, "Waiting for wand...\nSwitch the wand on.");
  lv_obj_align_to(lbl_overlay, chart, LV_ALIGN_CENTER, 0, 0);

  lbl_toast = make_label(scr, &lv_font_montserrat_16, 0x101010);
  lv_obj_set_style_bg_color(lbl_toast, lv_color_hex(0xFFD700), 0);
  lv_obj_set_style_bg_opa(lbl_toast, LV_OPA_COVER, 0);
  lv_obj_set_style_pad_hor(lbl_toast, 14, 0);
  lv_obj_set_style_pad_ver(lbl_toast, 8, 0);
  lv_obj_set_style_radius(lbl_toast, 6, 0);
  lv_obj_align(lbl_toast, LV_ALIGN_TOP_MID, 0, 170);
  lv_obj_add_flag(lbl_toast, LV_OBJ_FLAG_HIDDEN);

  update_counts_label();
  apply_channels_layout();                   // also draws the CCT / result cards
  build_wake_layer();                        // last, so it sits on top
  show_warmup_reminder();                    // power-up reminder, until OK is pressed
}

// Popup text and button for each step of waking the wand
static void set_wake_ui(WakeUi st) {
  switch (st) {
    case WAKE_UI_ASLEEP:
      label_fmt(lbl_wake,
        "The wand is asleep to save battery.\n"
        "Sleep mode comes back on after %d min\nof no light.", WAND_IDLE_MIN);
      label_color(lbl_wake, 0xB8BFCC);
      label_set(lbl_wake_btn, LV_SYMBOL_POWER "  TURN OFF SLEEP MODE");
      lv_obj_clear_state(btn_wake, LV_STATE_DISABLED);
      break;
    case WAKE_UI_WAKING:
      label_set(lbl_wake, "Waking the wand...\nThis takes up to 5 seconds.");
      label_color(lbl_wake, 0xC0A100);
      label_set(lbl_wake_btn, "WAKING...");
      lv_obj_add_state(btn_wake, LV_STATE_DISABLED);
      break;
    case WAKE_UI_FAILED:
      if (wake_id) label_fmt(lbl_wake, "%s didn't answer.\nTRY AGAIN calls either wand.", wand_name(wake_id));
      else         label_set(lbl_wake, "No wand answered.\nCheck it's in range, then try again.");
      wake_any_next = true;
      label_color(lbl_wake, 0xFF4D4D);
      label_set(lbl_wake_btn, LV_SYMBOL_REFRESH "  TRY AGAIN");
      lv_obj_clear_state(btn_wake, LV_STATE_DISABLED);
      break;
  }
}

// "Turn off sleep mode" button: call the wand for WAKE_BURST_MS
static void wake_btn_cb(lv_event_t *e) {
  wake_id = wake_any_next ? 0 : rx_pref_wand;   // the wand in use; either after a failed try
  wake_any_next = false;
  wake_until = millis() + WAKE_BURST_MS;
  if (wake_until == 0) wake_until = 1;
  set_wake_ui(WAKE_UI_WAKING);
}

// "SLEEP MODE" popup: dimmed full-screen layer (blocks the buttons behind it)
// with a card in the middle. Hidden until the wand reports it's asleep.
static void build_wake_layer() {
  wake_layer = lv_obj_create(lv_scr_act());
  lv_obj_remove_style_all(wake_layer);
  lv_obj_set_size(wake_layer, SCREEN_W, SCREEN_H);
  lv_obj_set_pos(wake_layer, 0, 0);
  lv_obj_set_style_bg_color(wake_layer, lv_color_hex(0x000000), 0);
  lv_obj_set_style_bg_opa(wake_layer, LV_OPA_70, 0);
  lv_obj_add_flag(wake_layer, LV_OBJ_FLAG_CLICKABLE);       // swallow taps outside the card
  lv_obj_clear_flag(wake_layer, LV_OBJ_FLAG_SCROLLABLE);

  lv_obj_t *card = lv_obj_create(wake_layer);
  lv_obj_set_size(card, 480, 300);
  lv_obj_center(card);
  lv_obj_set_style_bg_color(card, lv_color_hex(0x0C1222), 0);
  lv_obj_set_style_border_color(card, lv_color_hex(0xC0A100), 0);
  lv_obj_set_style_border_width(card, 3, 0);
  lv_obj_set_style_radius(card, 14, 0);
  lv_obj_set_style_pad_all(card, 20, 0);
  lv_obj_clear_flag(card, LV_OBJ_FLAG_SCROLLABLE);

  lv_obj_t *title = make_label(card, &lv_font_montserrat_28, 0xC0A100);
  label_set(title, LV_SYMBOL_EYE_CLOSE "  SLEEP MODE");
  lv_obj_align(title, LV_ALIGN_TOP_MID, 0, 0);

  lbl_wake = make_label(card, &lv_font_montserrat_16, 0xB8BFCC);
  lv_obj_set_style_text_align(lbl_wake, LV_TEXT_ALIGN_CENTER, 0);
  lv_obj_set_width(lbl_wake, 440);
  lv_obj_align(lbl_wake, LV_ALIGN_TOP_MID, 0, 52);

  btn_wake = lv_btn_create(card);
  lv_obj_set_size(btn_wake, 380, 80);
  lv_obj_align(btn_wake, LV_ALIGN_BOTTOM_MID, 0, 0);
  lv_obj_set_style_radius(btn_wake, 10, 0);
  lv_obj_set_style_bg_color(btn_wake, lv_color_hex(0x1F7A4D), 0);
  lv_obj_set_style_bg_color(btn_wake, lv_color_hex(0x3A4660), LV_STATE_DISABLED);
  lv_obj_add_event_cb(btn_wake, wake_btn_cb, LV_EVENT_CLICKED, NULL);
  lbl_wake_btn = make_label(btn_wake, &lv_font_montserrat_20, 0xFFFFFF);
  lv_obj_center(lbl_wake_btn);

  set_wake_ui(WAKE_UI_ASLEEP);
  lv_obj_add_flag(wake_layer, LV_OBJ_FLAG_HIDDEN);
}

// "WAND N NOT DETECTED" popup: dimmed layer + card, like the sleep popup.
// Built the first time it's needed, then hidden/shown.
static void lost_search_cb(lv_event_t *e);

static void build_lost_layer() {
  lost_layer = lv_obj_create(lv_scr_act());
  lv_obj_remove_style_all(lost_layer);
  lv_obj_set_size(lost_layer, SCREEN_W, SCREEN_H);
  lv_obj_set_style_bg_color(lost_layer, lv_color_hex(0x000000), 0);
  lv_obj_set_style_bg_opa(lost_layer, LV_OPA_60, 0);
  lv_obj_add_flag(lost_layer, LV_OBJ_FLAG_CLICKABLE);
  lv_obj_clear_flag(lost_layer, LV_OBJ_FLAG_SCROLLABLE);

  lv_obj_t *card = lv_obj_create(lost_layer);
  lv_obj_set_size(card, 520, 300);
  lv_obj_center(card);
  lv_obj_set_style_bg_color(card, lv_color_hex(0x0C1222), 0);
  lv_obj_set_style_border_color(card, lv_color_hex(0xC03939), 0);
  lv_obj_set_style_border_width(card, 3, 0);
  lv_obj_set_style_radius(card, 14, 0);
  lv_obj_set_style_pad_all(card, 20, 0);
  lv_obj_clear_flag(card, LV_OBJ_FLAG_SCROLLABLE);

  lbl_lost_title = make_label(card, &lv_font_montserrat_28, 0xFF6B6B);
  lv_obj_align(lbl_lost_title, LV_ALIGN_TOP_MID, 0, 0);
  lbl_lost_msg = make_label(card, &lv_font_montserrat_20, 0xE6E9EF);
  lv_obj_set_style_text_align(lbl_lost_msg, LV_TEXT_ALIGN_CENTER, 0);
  lv_obj_set_width(lbl_lost_msg, 470);
  lv_label_set_long_mode(lbl_lost_msg, LV_LABEL_LONG_WRAP);
  lv_obj_align(lbl_lost_msg, LV_ALIGN_TOP_MID, 0, 52);

  btn_lost = lv_btn_create(card);
  lv_obj_set_size(btn_lost, 280, 64);
  lv_obj_align(btn_lost, LV_ALIGN_BOTTOM_MID, 0, 0);
  lv_obj_set_style_radius(btn_lost, 10, 0);
  lv_obj_set_style_bg_color(btn_lost, lv_color_hex(0x1F7A4D), 0);
  lv_obj_add_event_cb(btn_lost, lost_search_cb, LV_EVENT_CLICKED, NULL);
  lv_obj_t *l = make_label(btn_lost, &lv_font_montserrat_20, 0xFFFFFF);
  label_set(l, LV_SYMBOL_REFRESH "  SEARCH NOW");
  lv_obj_center(l);
  lv_obj_add_flag(lost_layer, LV_OBJ_FLAG_HIDDEN);
}

// Power-up reminder: LED colour drifts while a fitting heats up, so fittings
// must be switched on for a few minutes before they're tested. Dimmed layer
// with a card, like the sleep popup; deleted when OK is pressed (no memory used
// after that).
#define WARMUP_MINUTES  5

static void warmup_ok_cb(lv_event_t *e) {
  if (warm_layer) { lv_obj_del(warm_layer); warm_layer = nullptr; }
}

static void show_warmup_reminder() {
  warm_layer = lv_obj_create(lv_scr_act());
  lv_obj_remove_style_all(warm_layer);
  lv_obj_set_size(warm_layer, SCREEN_W, SCREEN_H);
  lv_obj_set_pos(warm_layer, 0, 0);
  lv_obj_set_style_bg_color(warm_layer, lv_color_hex(0x000000), 0);
  lv_obj_set_style_bg_opa(warm_layer, LV_OPA_70, 0);
  lv_obj_add_flag(warm_layer, LV_OBJ_FLAG_CLICKABLE);       // swallow taps outside the card
  lv_obj_clear_flag(warm_layer, LV_OBJ_FLAG_SCROLLABLE);

  lv_obj_t *card = lv_obj_create(warm_layer);
  lv_obj_set_size(card, 560, 320);
  lv_obj_center(card);
  lv_obj_set_style_bg_color(card, lv_color_hex(0x0C1222), 0);
  lv_obj_set_style_border_color(card, lv_color_hex(0xE08A00), 0);
  lv_obj_set_style_border_width(card, 3, 0);
  lv_obj_set_style_radius(card, 14, 0);
  lv_obj_set_style_pad_all(card, 20, 0);
  lv_obj_clear_flag(card, LV_OBJ_FLAG_SCROLLABLE);

  lv_obj_t *title = make_label(card, &lv_font_montserrat_28, 0xE08A00);
  label_set(title, LV_SYMBOL_WARNING "  WARM UP THE LIGHTS");
  lv_obj_align(title, LV_ALIGN_TOP_MID, 0, 0);

  lv_obj_t *msg = make_label(card, &lv_font_montserrat_20, 0xE6E9EF);
  lv_obj_set_style_text_align(msg, LV_TEXT_ALIGN_CENTER, 0);
  lv_obj_set_width(msg, 510);
  lv_label_set_long_mode(msg, LV_LABEL_LONG_WRAP);
  label_fmt(msg, "Switch each fitting on for at least %d minutes before testing.\n\n"
                 "LED colour drifts while it heats up, so a cold fitting can read the wrong CCT.",
            WARMUP_MINUTES);
  lv_obj_align(msg, LV_ALIGN_TOP_MID, 0, 50);

  lv_obj_t *btn = lv_btn_create(card);
  lv_obj_set_size(btn, 300, 70);
  lv_obj_align(btn, LV_ALIGN_BOTTOM_MID, 0, 0);
  lv_obj_set_style_radius(btn, 10, 0);
  lv_obj_set_style_bg_color(btn, lv_color_hex(0x1F7A4D), 0);
  lv_obj_add_event_cb(btn, warmup_ok_cb, LV_EVENT_CLICKED, NULL);
  lv_obj_t *lbl = make_label(btn, &lv_font_montserrat_20, 0xFFFFFF);
  label_set(lbl, "OK, GOT IT");
  lv_obj_center(lbl);
  restack();
}

static void show_overlay(const char *msg, uint32_t colour) {
  bool hidden = lv_obj_has_flag(lbl_overlay, LV_OBJ_FLAG_HIDDEN);
  if (!hidden && strcmp(lv_label_get_text(lbl_overlay), msg) == 0) return;  // already showing
  label_set(lbl_overlay, msg);
  label_color(lbl_overlay, colour);
  lv_obj_align_to(lbl_overlay, cfg.hide_channels ? card_std : chart, LV_ALIGN_CENTER, 0, 0);
  lv_obj_clear_flag(lbl_overlay, LV_OBJ_FLAG_HIDDEN);
  lv_obj_move_foreground(lbl_overlay);
  restack();                                 // Settings / sleep popup stay on top
}

static void hide_overlay() {
  if (!lv_obj_has_flag(lbl_overlay, LV_OBJ_FLAG_HIDDEN))
    lv_obj_add_flag(lbl_overlay, LV_OBJ_FLAG_HIDDEN);
}


// ═════════════════════════════════════════════════════════════════════════════
//  Settings screen (gear button, top right)
//  Built when opened and deleted when closed, so it uses no LVGL memory
//  the rest of the time. Everything is saved to flash on DONE.
// ═════════════════════════════════════════════════════════════════════════════

static lv_obj_t *sw_pf, *sw_dim, *sl_bright;
static lv_obj_t *lbl_tol_k, *lbl_tol_duv, *lbl_set_counts, *lbl_bright;
static lv_obj_t *btn_reset_counts;
static uint32_t  reset_armed_ms = 0;                      // "tap again to confirm"
static uint8_t   applied_brightness = 255;

static void set_backlight(uint8_t pct) {
  if (pct == applied_brightness) return;
  applied_brightness = pct;
  ledcWrite(BACKLIGHT_PIN, (uint32_t)pct * 255 / 100);
}

static void restack() {
  if (set_panel) lv_obj_move_foreground(set_panel);
  if (lost_layer && !lv_obj_has_flag(lost_layer, LV_OBJ_FLAG_HIDDEN))
    lv_obj_move_foreground(lost_layer);
  if (warm_layer) lv_obj_move_foreground(warm_layer);
  if (wake_layer && !lv_obj_has_flag(wake_layer, LV_OBJ_FLAG_HIDDEN))
    lv_obj_move_foreground(wake_layer);
}

// ─── Small builders ──────────────────────────────────────────────────────────
static lv_obj_t *s_label(lv_obj_t *p, int x, int y, const lv_font_t *f, uint32_t col, const char *txt) {
  lv_obj_t *l = make_label(p, f, col);
  label_set(l, txt);
  lv_obj_set_pos(l, x, y);
  return l;
}

static lv_obj_t *s_button(lv_obj_t *p, int x, int y, int w, int h, const char *txt,
                          uint32_t col, lv_event_cb_t cb, intptr_t id) {
  lv_obj_t *b = lv_btn_create(p);
  lv_obj_set_pos(b, x, y);
  lv_obj_set_size(b, w, h);
  lv_obj_set_style_radius(b, 8, 0);
  lv_obj_set_style_bg_color(b, lv_color_hex(col), 0);
  lv_obj_add_event_cb(b, cb, LV_EVENT_CLICKED, (void *)id);
  lv_obj_t *l = make_label(b, &lv_font_montserrat_16, 0xFFFFFF);
  label_set(l, txt);
  lv_obj_center(l);
  return b;
}

static void s_button_text(lv_obj_t *b, const char *txt) {
  label_set(lv_obj_get_child(b, 0), txt);
}

// ─── Pass / Fail tab ─────────────────────────────────────────────────────────
static void refresh_pf_tab() {
  if (cfg.pf_mode) lv_obj_add_state(sw_pf, LV_STATE_CHECKED);
  else             lv_obj_clear_state(sw_pf, LV_STATE_CHECKED);


  label_fmt(lbl_tol_k, "+/- %u K", cfg.tol_k);
  label_fmt(lbl_tol_duv, "+/- 0.%03u", cfg.tol_duv_milli);
  label_fmt(lbl_set_counts, LV_SYMBOL_OK " %lu passed     " LV_SYMBOL_CLOSE " %lu failed",
            (unsigned long)cfg.n_pass, (unsigned long)cfg.n_fail);
}

static void pf_switch_cb(lv_event_t *e) {
  cfg.pf_mode = lv_obj_has_state(sw_pf, LV_STATE_CHECKED) ? 1 : 0;
  apply_mode();
}

// Steppers: id 0/1 = CCT tolerance -/+, 2/3 = Duv tolerance -/+
static void stepper_cb(lv_event_t *e) {
  int id = (int)(intptr_t)lv_event_get_user_data(e);
  switch (id) {
    case 0: if (cfg.tol_k > 25)          cfg.tol_k -= 25;        break;
    case 1: if (cfg.tol_k < 500)         cfg.tol_k += 25;        break;
    case 2: if (cfg.tol_duv_milli > 1)   cfg.tol_duv_milli -= 1; break;
    case 3: if (cfg.tol_duv_milli < 20)  cfg.tol_duv_milli += 1; break;
  }
  refresh_pf_tab();
  update_cct_ui();
}

static void reset_counts_cb(lv_event_t *e) {
  if (!reset_armed_ms) {                     // first tap: ask to confirm
    reset_armed_ms = millis() | 1;
    s_button_text(btn_reset_counts, "TAP AGAIN TO RESET");
    return;
  }
  reset_armed_ms = 0;
  cfg.n_pass = cfg.n_fail = 0;
  s_button_text(btn_reset_counts, "RESET COUNTERS");
  refresh_pf_tab();
  update_counts_label();
}

static void make_stepper(lv_obj_t *p, int y, int id_minus, lv_obj_t **val) {
  lv_obj_t *m  = s_button(p, 300, y, 60, 46, LV_SYMBOL_MINUS, 0x1B2A4A, stepper_cb, id_minus);
  lv_obj_t *pl = s_button(p, 490, y, 60, 46, LV_SYMBOL_PLUS,  0x1B2A4A, stepper_cb, id_minus + 1);
  lv_obj_add_event_cb(m,  stepper_cb, LV_EVENT_LONG_PRESSED_REPEAT, (void *)(intptr_t)id_minus);
  lv_obj_add_event_cb(pl, stepper_cb, LV_EVENT_LONG_PRESSED_REPEAT, (void *)(intptr_t)(id_minus + 1));
  *val = make_label(p, &lv_font_montserrat_20, 0xFFD700);
  lv_obj_set_width(*val, 120);
  lv_obj_set_style_text_align(*val, LV_TEXT_ALIGN_CENTER, 0);
  lv_obj_set_pos(*val, 365, y + 12);
}

static void build_pf_tab(lv_obj_t *t) {
  const uint32_t TXT = 0xD8DCE6, DIM = 0x788085;
  s_label(t, 0, 10, &lv_font_montserrat_20, TXT, "Pass / Fail mode");
  sw_pf = lv_switch_create(t);
  lv_obj_set_size(sw_pf, 76, 38);
  lv_obj_set_pos(sw_pf, 300, 4);
  lv_obj_add_event_cb(sw_pf, pf_switch_cb, LV_EVENT_VALUE_CHANGED, NULL);
  s_label(t, 400, 4, &lv_font_montserrat_14, DIM,
          "Shows PASS / FAIL against the target,\nwith a MEASURE button and counters");

  s_label(t, 0, 86, &lv_font_montserrat_20, TXT, "CCT tolerance");
  make_stepper(t, 76, 0, &lbl_tol_k);
  s_label(t, 0, 150, &lv_font_montserrat_20, TXT, "Duv tolerance");
  make_stepper(t, 140, 2, &lbl_tol_duv);

  s_label(t, 0, 214, &lv_font_montserrat_20, TXT, "Counters");
  lbl_set_counts = s_label(t, 300, 216, &lv_font_montserrat_16, TXT, "");
  btn_reset_counts = s_button(t, 560, 204, 200, 46, "RESET COUNTERS", 0x5A2A2A, reset_counts_cb, 0);

  s_label(t, 0, 286, &lv_font_montserrat_14, DIM,
          "The target CCT is picked on the main screen, under COUNTS.");
  refresh_pf_tab();
}

// ─── Display tab ─────────────────────────────────────────────────────────────
static void bright_cb(lv_event_t *e) {
  cfg.brightness = (uint8_t)lv_slider_get_value(sl_bright);
  label_fmt(lbl_bright, "%u %%", cfg.brightness);
  set_backlight(cfg.brightness);
}

static void dim_cb(lv_event_t *e) {
  cfg.dim_sleep = lv_obj_has_state(sw_dim, LV_STATE_CHECKED) ? 1 : 0;
}

// "Switch to wand N": pick the other wand, wake it; the old one is then sent
// to sleep automatically once the new one is heard
static void switch_wand_cb(lv_event_t *e) {
  if (switch_to) return;                       // already calling
  uint8_t target = (cur_wand == SPARE_WAND) ? MAIN_WAND : SPARE_WAND;
  switch_from = cur_wand;
  switch_to   = target;
  portENTER_CRITICAL(&rx_lock);
  rx_pref_wand = target;
  portEXIT_CRITICAL(&rx_lock);
  wake_id    = target;
  wake_until = millis() + WAKE_BURST_MS + 4000;
  static char msg[48];
  snprintf(msg, sizeof(msg), "Calling %s...", wand_lc(target));
  show_toast(msg);
}

// Top-bar switch button: shows which wand it would switch to
static void refresh_switch_btn() {
  if (!lbl_switch_main) return;
  if (switch_to) {
    label_set(lbl_switch_main, "CALLING...");
    lv_obj_add_state(btn_switch_main, LV_STATE_DISABLED);
  } else {
    label_set(lbl_switch_main, cur_wand == SPARE_WAND ? LV_SYMBOL_SHUFFLE "  WAND 1" : LV_SYMBOL_SHUFFLE "  SPARE WAND");
    lv_obj_clear_state(btn_switch_main, LV_STATE_DISABLED);
  }
}

static void build_display_tab(lv_obj_t *t) {
  const uint32_t TXT = 0xD8DCE6, DIM = 0x788085;
  s_label(t, 0, 10, &lv_font_montserrat_20, TXT, "Brightness");
  sl_bright = lv_slider_create(t);
  lv_obj_set_pos(sl_bright, 300, 18);
  lv_obj_set_size(sl_bright, 330, 16);
  lv_slider_set_range(sl_bright, 10, 100);
  lv_slider_set_value(sl_bright, cfg.brightness, LV_ANIM_OFF);
  lv_obj_set_ext_click_area(sl_bright, 16);
  lv_obj_add_event_cb(sl_bright, bright_cb, LV_EVENT_VALUE_CHANGED, NULL);
  lbl_bright = s_label(t, 660, 10, &lv_font_montserrat_20, 0xFFD700, "");
  label_fmt(lbl_bright, "%u %%", cfg.brightness);

  s_label(t, 0, 76, &lv_font_montserrat_20, TXT, "Dim while wand sleeps");
  sw_dim = lv_switch_create(t);
  lv_obj_set_size(sw_dim, 76, 38);
  lv_obj_set_pos(sw_dim, 300, 70);
  if (cfg.dim_sleep) lv_obj_add_state(sw_dim, LV_STATE_CHECKED);
  lv_obj_add_event_cb(sw_dim, dim_cb, LV_EVENT_VALUE_CHANGED, NULL);
  s_label(t, 400, 72, &lv_font_montserrat_14, DIM, "Turns the screen down to save power\nwhile the SLEEP MODE popup is up");

  char about[240];
  snprintf(about, sizeof(about),
           "Display MAC   %s\nWi-Fi channel   %d\nCalibration   wand 1: %d points, spare wand: %s (fixed in the code)\n\n"
           "Settings are saved when you tap DONE and kept after power-off.",
           WiFi.macAddress().c_str(), WIFI_CHANNEL, CCT_CAL_POINTS,
           CCT_CAL_POINTS_SPARE > 0 ? "calibrated" : "not yet");
  s_label(t, 0, 160, &lv_font_montserrat_14, DIM, about);
}

// ─── Open / close ────────────────────────────────────────────────────────────
static void close_settings_cb(lv_event_t *e) {
  cfg_save();
  settings_open = false;
  lv_obj_del_async(set_panel);
  set_panel = nullptr;
  reset_armed_ms = 0;
  // Bring the main screen up to date
  refresh_hold_button();
  update_counts_label();
  replot();
  update_info();
  update_cct_ui();
}

static void open_settings() {
  if (set_panel) return;
  settings_open = true;

  set_panel = lv_obj_create(lv_scr_act());
  lv_obj_remove_style_all(set_panel);
  lv_obj_set_size(set_panel, SCREEN_W, SCREEN_H);
  lv_obj_set_style_bg_color(set_panel, lv_color_hex(0x101626), 0);
  lv_obj_set_style_bg_opa(set_panel, LV_OPA_COVER, 0);
  lv_obj_add_flag(set_panel, LV_OBJ_FLAG_CLICKABLE);
  lv_obj_clear_flag(set_panel, LV_OBJ_FLAG_SCROLLABLE);

  s_label(set_panel, 20, 14, &lv_font_montserrat_28, 0xD8DCE6, LV_SYMBOL_SETTINGS "  Settings");
  s_button(set_panel, SCREEN_W - 150, 8, 136, 44, LV_SYMBOL_OK "  DONE", 0x1F7A4D, close_settings_cb, 0);

  lv_obj_t *tv = lv_tabview_create(set_panel, LV_DIR_TOP, 50);
  lv_obj_set_pos(tv, 0, 60);
  lv_obj_set_size(tv, SCREEN_W, SCREEN_H - 60);
  lv_obj_set_style_bg_color(tv, lv_color_hex(0x101626), 0);
  lv_obj_t *tabs = lv_tabview_get_tab_btns(tv);
  lv_obj_set_style_text_font(tabs, &lv_font_montserrat_16, 0);
  lv_obj_set_style_bg_color(tabs, lv_color_hex(0x0C1222), 0);
  lv_obj_clear_flag(lv_tabview_get_content(tv), LV_OBJ_FLAG_SCROLLABLE);   // tap the tabs, no swiping

  lv_obj_t *t1 = lv_tabview_add_tab(tv, "Pass / Fail");
  lv_obj_t *t3 = lv_tabview_add_tab(tv, "Display");
  lv_obj_t *pages[] = {t1, t3};
  for (lv_obj_t *t : pages) {
    lv_obj_set_style_pad_all(t, 20, 0);
    lv_obj_clear_flag(t, LV_OBJ_FLAG_SCROLLABLE);
  }
  build_pf_tab(t1);
  build_display_tab(t3);

  restack();
}

// Called 4x a second while Settings is open
static void settings_tick(uint32_t now) {
  if (!settings_open || !set_panel) return;
  if (reset_armed_ms && now - reset_armed_ms > 3000) {
    reset_armed_ms = 0;
    s_button_text(btn_reset_counts, "RESET COUNTERS");
  }
}


// ═════════════════════════════════════════════════════════════════════════════
//  Setup
// ═════════════════════════════════════════════════════════════════════════════

void setup() {
  Serial.begin(115200);
  delay(300);
  Serial.println("\n=== AS7341 CCT TESTER (CrowPanel 7.0) ===");
  cfg_load();
  wand_pref_load();
  Serial.printf("Mode: %s, target %u K +/-%u K, Duv +/-0.%03u, calibration points: wand 1 %d, spare wand %d\n",
                cfg.pf_mode ? "PASS/FAIL" : "live", cfg.target_k, cfg.tol_k, cfg.tol_duv_milli,
                CCT_CAL_POINTS, CCT_CAL_POINTS_SPARE);

  board = new Board();
  board->init();

  // Steadier RGB panel: bigger bounce buffer, slightly slower pixel clock.
  // Stops rows of pixels shifting / glitching while Wi-Fi is busy.
  if (board->getLCD() && board->getLCD()->getBus() &&
      board->getLCD()->getBus()->getBasicAttributes().type == ESP_PANEL_BUS_TYPE_RGB) {
    auto *rgb = static_cast<BusRGB *>(board->getLCD()->getBus());
    rgb->configRGB_BounceBufferSize(SCREEN_W * DISPLAY_BOUNCE_LINES);
    rgb->configRGB_FreqHz(DISPLAY_PCLK_HZ);
  }

  if (board->begin()) {
    display_ok = true;
    if (board->getBacklight()) board->getBacklight()->setBrightness(100);
    ledcAttach(BACKLIGHT_PIN, 5000, 8);      // PWM on the backlight for brightness control
    set_backlight(cfg.brightness);
  } else {
    Serial.println("Display init FAILED - check the board selection in ESP32_Display_Panel");
  }

  espnow_ok = init_espnow();

  if (display_ok) {
    lv_init();
    lv_disp_draw_buf_init(&draw_buf, lvgl_buf, NULL, SCREEN_W * SCREEN_H / 10);

    static lv_disp_drv_t disp_drv;
    lv_disp_drv_init(&disp_drv);
    disp_drv.hor_res  = SCREEN_W;
    disp_drv.ver_res  = SCREEN_H;
    disp_drv.flush_cb = disp_flush;
    disp_drv.draw_buf = &draw_buf;
    lv_disp_t *disp = lv_disp_drv_register(&disp_drv);
    lv_disp_set_theme(disp, lv_theme_default_init(disp, lv_palette_main(LV_PALETTE_BLUE),
                                                  lv_palette_main(LV_PALETTE_TEAL), true,
                                                  &lv_font_montserrat_14));

    if (board->getTouch()) {
      static lv_indev_drv_t indev_drv;
      lv_indev_drv_init(&indev_drv);
      indev_drv.type    = LV_INDEV_TYPE_POINTER;
      indev_drv.read_cb = touch_read;
      lv_indev_drv_register(&indev_drv);
    } else {
      Serial.println("No touch controller - HOLD / scale buttons won't respond");
    }

    build_ui();
    if (!espnow_ok) show_overlay("RADIO FAULT\nESP-NOW failed to start. Restart the display.", 0xC03939);
  }
}


// ═════════════════════════════════════════════════════════════════════════════
//  Loop
// ═════════════════════════════════════════════════════════════════════════════

void loop() {
  static uint32_t last_tick = millis();
  static uint32_t last_chart_ms = 0, last_status_ms = 0, last_serial_ms = 0;
  static uint32_t last_count = 0, last_bad = 0;
  static float    pkt_rate = 0;
  static bool     prev_link_ok = false, ever_connected = false, first_packet = true;
  static struct_message pending;
  static uint16_t live_status = 0;
  static bool     pending_new = false;

  if (display_ok) {
    uint32_t t = millis();
    lv_tick_inc(t - last_tick);
    last_tick = t;
    lv_timer_handler();
  }

  // ── Snapshot of the receive state ─────────────────────────────────────────
  struct_message pkt;
  bool got = false;
  int rssi, bad_len;
  uint32_t last_rx, count, bad, wrong_id, asleep_ms, other_ms;
  uint8_t mac[6], other_wand;

  portENTER_CRITICAL(&rx_lock);
  if (rx_new) { pkt = rx_pkt; rx_new = false; got = true; }
  rssi = rx_rssi;  last_rx = rx_last_ms;  count = rx_count;
  bad = rx_bad_size;  bad_len = rx_bad_len;  wrong_id = rx_wrong_id;
  asleep_ms = rx_asleep_ms;
  other_wand = rx_other_wand;  other_ms = rx_other_ms;
  memcpy(mac, rx_mac, 6);
  portEXIT_CRITICAL(&rx_lock);

  uint32_t now = millis();
  link_ok = (last_rx != 0) && (now - last_rx < LINK_TIMEOUT_MS);

  // Another wand is transmitting too: its readings are ignored, and it's told
  // to go to sleep (repeated until it goes quiet). It stays asleep until it's
  // picked in Settings, or a tap can't reach the wand in use.
  if (other_ms && now - other_ms < 1500) {
    static uint32_t last_sleep_send = 0, last_other_note = 0;
    if (now - last_sleep_send >= 300) {
      last_sleep_send = now;
      static const uint8_t bcast[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
      ctrl_packet_t c = {CTRL_MAGIC, CTRL_SLEEP, other_wand};
      esp_now_send(bcast, (const uint8_t *)&c, sizeof(c));
    }
    if (last_other_note == 0 || now - last_other_note > 15000) {
      last_other_note = now;
      static char omsg[64];
      snprintf(omsg, sizeof(omsg), "%s was also on: sending it to sleep", wand_name(other_wand));
      show_toast(omsg);
      Serial.println(omsg);
    }
  }

  // Settings "switch wand": done once the new wand is heard, else give up
  if (switch_to) {
    if (cur_wand == switch_to && link_ok) {
      switch_to = 0;
    } else if (wake_until == 0) {
      static char smsg[72];
      snprintf(smsg, sizeof(smsg), LV_SYMBOL_WARNING "  %s didn't answer: staying on %s",
               wand_name(switch_to), wand_lc(switch_from));
      show_toast(smsg);
      Serial.println(smsg);
      portENTER_CRITICAL(&rx_lock);
      rx_pref_wand = switch_from;
      portEXIT_CRITICAL(&rx_lock);
      switch_to = 0;
    }
  }
  refresh_switch_btn();


  // Wand asleep = it said so recently, after its last reading
  bool wand_asleep = !link_ok && asleep_ms != 0 &&
                     (int32_t)(asleep_ms - last_rx) >= 0 &&
                     now - asleep_ms < 3 * WAND_SLEEP_CHECK_MS;

  // ── Calling a sleeping wand after a tap ───────────────────────────────────
  if (wake_until) {
    bool answered = link_ok && (wake_id == 0 || cur_wand == wake_id);
    if (answered || (int32_t)(now - wake_until) >= 0) {
      if (!link_ok && display_ok)
        set_wake_ui(WAKE_UI_FAILED);
      wake_until = 0;
    } else {
      static uint32_t last_wake_send = 0;
      if (now - last_wake_send >= WAKE_SEND_EVERY_MS) {
        last_wake_send = now;
        static const uint8_t bcast[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
        ctrl_packet_t c = {CTRL_MAGIC, CTRL_WAKE, EXPECTED_WAND_ID ? (uint8_t)EXPECTED_WAND_ID : wake_id};
        esp_now_send(bcast, (const uint8_t *)&c, sizeof(c));
      }
    }
  }

  // ── Wand NOT DETECTED: it went quiet without saying it was going to sleep
  //    (flat battery, out of range...). Call every wand; whichever answers
  //    first becomes the wand in use (the other is then sent to sleep).
  {
    static uint32_t boot_ms = 0;
    if (!boot_ms) boot_ms = now ? now : 1;
    static uint8_t  lost_wand = 0;
    uint32_t silent = last_rx ? now - last_rx : now - boot_ms;
    bool lost = espnow_ok && display_ok && !link_ok && !wand_asleep && !wake_until &&
                !switch_to && !warm_layer && silent > WAND_LOST_MS;
    if (lost) {
      if (!lost_layer) build_lost_layer();
      if (lv_obj_has_flag(lost_layer, LV_OBJ_FLAG_HIDDEN)) {
        lost_wand = cur_wand;
        search_until = now + SEARCH_BURST_MS;
        search_next  = 0;
        lv_obj_clear_flag(lost_layer, LV_OBJ_FLAG_HIDDEN);
        restack();
        Serial.printf("%s not detected: searching for a wand\n", wand_name(lost_wand));
      }
      if (search_now || (search_next && (int32_t)(now - search_next) >= 0)) {
        search_now   = false;
        search_until = now + SEARCH_BURST_MS;
        search_next  = 0;
      }
      uint8_t other = (lost_wand == SPARE_WAND) ? MAIN_WAND : SPARE_WAND;
      label_fmt(lbl_lost_title, LV_SYMBOL_WARNING "  %s NOT DETECTED", wand_up(lost_wand));
      if (search_until) {
        if ((int32_t)(now - search_until) < 0) {
          static uint32_t last_call = 0;
          if (now - last_call >= WAKE_SEND_EVERY_MS) {
            last_call = now;
            static const uint8_t bcast[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
            ctrl_packet_t c = {CTRL_MAGIC, CTRL_WAKE, (uint8_t)EXPECTED_WAND_ID};   // 0 = any wand
            esp_now_send(bcast, (const uint8_t *)&c, sizeof(c));
          }
          label_fmt(lbl_lost_msg, "Searching for %s...\n\nThe display will switch to whichever wand answers.", wand_lc(other));
          label_color(lbl_lost_msg, 0xE6E9EF);
          lv_obj_add_state(btn_lost, LV_STATE_DISABLED);
        } else {
          search_until = 0;
          search_next  = now + SEARCH_RETRY_MS;
          Serial.println("No wand answered the search");
        }
      } else {
        label_fmt(lbl_lost_msg, "No wand answered.\nCheck the wands are charged and in range.\nSearching again in %lu s.",
                  (unsigned long)(((int32_t)(search_next - now) > 0 ? search_next - now : 0) / 1000));
        label_color(lbl_lost_msg, 0xFFB0B0);
        lv_obj_clear_state(btn_lost, LV_STATE_DISABLED);
      }
    } else if (lost_layer && !lv_obj_has_flag(lost_layer, LV_OBJ_FLAG_HIDDEN)) {
      lv_obj_add_flag(lost_layer, LV_OBJ_FLAG_HIDDEN);
      search_until = 0;
      search_next  = 0;
    }
  }

  if (got) {
    ever_connected = true;
    live_status = pkt.s1_channels[STATUS_CH];       // sensor status, even while HOLD
    static uint8_t prev_missing = 0;
    uint8_t missing_now = status_missing(live_status);
    if (display_ok && missing_now != prev_missing) {
      static char msg[64];
      if (missing_now & ~prev_missing)
        snprintf(msg, sizeof(msg), LV_SYMBOL_WARNING "  Sensor %s stopped responding",
                 sensor_list(missing_now & ~prev_missing));
      else
        snprintf(msg, sizeof(msg), LV_SYMBOL_OK "  Sensor %s is back", sensor_list(prev_missing & ~missing_now));
      show_toast(msg);
      Serial.println(msg);
      if (meas_state != MEAS_RUNNING) update_cct_ui();
    }
    prev_missing = missing_now;
    if (first_packet) {
      first_packet = false;
      Serial.printf("First packet from %s (MAC %02X:%02X:%02X:%02X:%02X:%02X)\n",
                    wand_lc(pkt.wand_id), mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
    }
    // Another wand (the spare): use its calibration, and don't average its
    // readings with the last wand's
    if (pkt.wand_id != cur_wand) {
      bool first = (cur_wand_seen == false);
      cur_wand = pkt.wand_id;
      cur_wand_seen = true;
      xyz_count = 0;
      portENTER_CRITICAL(&rx_lock);
      rx_pref_wand = cur_wand;                   // the wand in use is the one a tap wakes
      portEXIT_CRITICAL(&rx_lock);
      if (prefs.getUChar("wand", 1) != cur_wand) prefs.putUChar("wand", cur_wand);
      if (meas_state == MEAS_RUNNING) {          // its readings were the old wand's
        meas_state = MEAS_IDLE;
        meas_msg   = "Wand changed: press MEASURE again";
        refresh_hold_button();
        Serial.println("MEASURE cancelled: wand changed");
      }
      if (!first || !wand_calibrated(cur_wand)) {
        static char wmsg[64];
        if (wand_calibrated(cur_wand))
          snprintf(wmsg, sizeof(wmsg), "Now using %s", wand_lc(cur_wand));
        else
          snprintf(wmsg, sizeof(wmsg), LV_SYMBOL_WARNING "  %s is not calibrated yet", wand_name(cur_wand));
        show_toast(wmsg);
        Serial.println(wmsg);
      }
    }
    cur_wand_seen = true;
    // CCT uses every packet (averaging), unless the reading is held
    if (!hold) {
      pending = pkt;
      pending_new = true;
      memcpy(ch_val, pkt.s1_channels, sizeof(ch_val));
      have_data = true;
      process_cct();
      if (meas_state == MEAS_RUNNING)                      // MEASURE: steady readings only
        measure_add(last_xyz, last_xyz_ok && cct_state != CCT_SENSOR_FAULT,
                    status_mismatch(pkt.s1_channels[STATUS_CH]),
                    status_missing(pkt.s1_channels[STATUS_CH]));
    } else if (meas_state == MEAS_DONE && display_ok) {
      check_result_still_valid(pkt.s1_channels);           // clears it on a new fitting
    }
  }

  if (display_ok && meas_state == MEAS_RUNNING) {
    if (now - meas_start >= MEASURE_MS && meas_n > 0) finish_measure();          // 3 s steady
    else if (now - meas_first_ms >= MEASURE_GIVE_UP_MS) give_up_measure();
  }

  // ── Screen update, at most every CHART_MIN_PERIOD_MS (not under Settings) ─
  if (display_ok && pending_new && !settings_open && now - last_chart_ms >= CHART_MIN_PERIOD_MS) {
    last_chart_ms = now;
    pending_new = false;
    autoscale(now);
    replot();
    update_info();
    update_cct_ui();
  }

  // ── Status (4 Hz) and Serial (1 Hz) ───────────────────────────────────────
  if (now - last_status_ms < 250) { delay(2); return; }
  uint32_t dt = now - last_status_ms;
  last_status_ms = now;

  pkt_rate = 0.7f * pkt_rate + 0.3f * ((count - last_count) * 1000.0f / dt);
  last_count = count;
  bool bad_recent = (bad != last_bad);
  last_bad = bad;

  if (!link_ok && meas_state == MEAS_DONE) release_result("wand signal lost");
  if (!link_ok && !hold && cct_state != CCT_NO_DATA) {
    cct_state = CCT_NO_DATA;                 // don't leave a stale CCT on screen
    xyz_count = 0;
    if (display_ok) update_cct_ui();
  }

  if (now - last_serial_ms >= 1000) {
    last_serial_ms = now;
    static const char *STATE_NAME[] = {"no data", "OK", "too dark", "saturated", "not white", "SENSOR FAULT"};
    Serial.printf("link=%s rssi=%d rate=%.1f/s | CCT %s: %.0f K (raw %.0f) Duv %+.4f (raw %+.4f) |",
                  link_ok ? "OK" : (wand_asleep ? "ASLEEP" : "DOWN"), rssi, pkt_rate, STATE_NAME[cct_state],
                  cct_k, cct_raw, cct_duv, duv_raw);
    for (int i = 0; i < NUM_CH; i++) Serial.printf(" %u", ch_val[i]);
    Serial.println(hold ? "  [HELD]" : "");
    if (bad_recent) {
      Serial.printf("  !! got a %d-byte packet, expected %u: wand and display structs differ\n",
                    bad_len, (unsigned)sizeof(struct_message));
    }
    if (wrong_id) Serial.printf("  (%lu packets from other wands ignored)\n", (unsigned long)wrong_id);
  }

  if (!display_ok) { delay(2); return; }

  if (meas_state == MEAS_RUNNING && !settings_open) update_cct_ui();   // countdown
  settings_tick(now);
  if (toast_until && (int32_t)(now - toast_until) >= 0) {
    toast_until = 0;
    lv_obj_add_flag(lbl_toast, LV_OBJ_FLAG_HIDDEN);
  }

  // Backlight: dimmed while the wand sleeps (if enabled in Settings)
  bool dim = cfg.dim_sleep && wand_asleep && !wake_until;
  set_backlight(dim ? min((uint8_t)DIM_BRIGHTNESS_PCT, cfg.brightness) : cfg.brightness);

  // Link label
  if (link_ok) {
    uint8_t fit = status_fitted(live_status), okm = status_ok(live_status);
    if (status_valid(live_status) && okm != fit) {          // a sensor has dropped out
      label_fmt(lbl_link, LV_SYMBOL_WARNING " SENSOR %s FAILED (%d/%d OK)",
                sensor_list(status_missing(live_status)), __builtin_popcount(okm),
                __builtin_popcount(fit));
      label_color(lbl_link, 0xFF4D4D);
    } else if (status_mismatch(live_status)) {             // a sensor disagrees
      label_fmt(lbl_link, LV_SYMBOL_WARNING " SENSOR %s MISMATCH",
                sensor_list(status_mismatch(live_status)));
      label_color(lbl_link, 0xFF4D4D);
    } else {
      if (!wand_calibrated(pending.wand_id)) {                 // spare not calibrated yet
        label_fmt(lbl_link, "%s UNCALIBRATED", wand_up(pending.wand_id));
        label_color(lbl_link, 0xE08A00);
      } else {
        label_fmt(lbl_link, "%s   %d dBm  %d.%d/s",
                  wand_up(pending.wand_id), rssi, (int)pkt_rate, (int)(pkt_rate * 10) % 10);
        label_color(lbl_link, rssi > -75 ? 0x64FFDA : 0xC0A100);
      }
    }
  } else if (wand_asleep) {
    label_set(lbl_link, "WAND ASLEEP");
    label_color(lbl_link, 0xC0A100);
  } else if (bad_recent) {
    label_fmt(lbl_link, "BAD PACKET: %d B (expected %u B)",
                          bad_len, (unsigned)sizeof(struct_message));
    label_color(lbl_link, 0xC03939);
  } else {
    label_set(lbl_link, ever_connected ? "NO SIGNAL" : "WAITING FOR WAND");
    label_color(lbl_link, ever_connected ? 0xC03939 : 0xC0A100);
  }

  // Overlay over the chart
  if (!espnow_ok) {
    // radio fault message stays up
  } else if (link_ok || hold || wand_asleep || wake_until) {
    hide_overlay();                          // asleep: the sleep popup says it all
  } else if (bad_recent) {
    show_overlay("PACKET SIZE MISMATCH\nThe wand's struct_message doesn't match this one.", 0xC03939);
  } else if (ever_connected) {
    show_overlay("WAND DISCONNECTED\nCheck it's powered and within range.", 0xC03939);
  } else {
    show_overlay("Waiting for wand...\nSwitch the wand on.", 0xC0A100);
  }

  // "Wand asleep - tap to wake" screen
  static bool wake_shown = false;
  bool want_wake_layer = (wand_asleep || wake_until) && !link_ok;
  if (want_wake_layer && !wake_shown) {
    if (!wake_until) set_wake_ui(WAKE_UI_ASLEEP);
    lv_obj_clear_flag(wake_layer, LV_OBJ_FLAG_HIDDEN);
    lv_obj_move_foreground(wake_layer);
  } else if (!want_wake_layer && wake_shown) {
    lv_obj_add_flag(wake_layer, LV_OBJ_FLAG_HIDDEN);
  }
  wake_shown = want_wake_layer;

  if (link_ok != prev_link_ok) {
    prev_link_ok = link_ok;
    lv_obj_invalidate(chart);
  }

  delay(2);
}
