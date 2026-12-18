/*
 * ============================================================================
 *  AS7341 SPECTRAL WAND - TRANSMITTER   (Seeed XIAO ESP32C3)
 * ============================================================================
 *  Reads up to 3 AS7341 spectral sensors through a TCA9548A I2C mux, averages
 *  them, and broadcasts the 11 channel readings to the CrowPanel
 *  (Spectral_Display.ino) over ESP-NOW, 2 times a second.
 *
 *  WIRING (XIAO ESP32C3)
 *    D4 (GPIO6) = SDA, D5 (GPIO7) = SCL, 3V3, GND  -> TCA9548A (address 0x70)
 *    AS7341 sensors on mux channels 0, 1, 2 (SENSOR_MUX_CH below).
 *    Every AS7341 is at 0x39, which is why the mux is needed.
 *    A missing sensor is skipped (the display shows e.g. "Sensors 2/3") and
 *    retried every 5 s, so a loose cable recovers by itself.
 *
 *  READINGS
 *    - Integration 50 ms (5 cycles of 100 Hz mains ripple, so LED driver
 *      ripple averages out). F1-F4 and F5-F8 are two back-to-back integrations.
 *      All sensors integrate at the same time.
 *    - Auto-gain (0.5x - 512x), shared by all sensors: the brightest channel is
 *      kept between 10 % and 85 % of full scale. A reading taken while the gain
 *      is changing is thrown away and re-taken straight away.
 *    - Still saturated at the lowest gain: the saturated channels are sent as
 *      65535, so the display shows SATURATED instead of a wrong CCT.
 *    - Each sensor's channels are corrected (SENSOR_GAIN) before averaging, so
 *      the three sensors agree to ~60 K instead of up to ~400 K.
 *    - Channel 10 carries a status word (gain + which sensors answered); the
 *      display shows it in the info line and warns if a sensor drops out.
 *    - Serial Monitor (115200): one line a second with gain, sensors, peak and
 *      all channels. Type r + Enter to re-scan the sensors.
 *
 *  USE_DUMMY_DATA 1 = the old simulated readings (no sensors needed), with the
 *  10 test scenes: type 1-9 to lock a scene, d for dark, 0 to auto-cycle.
 *
 *  DEEP SLEEP: after IDLE_BEFORE_SLEEP_MS of low light with no significant
 *  change, the wand tells the display it's going to sleep and deep-sleeps.
 *  Its radio is off then, so it can't hear the screen directly: every
 *  SLEEP_CHECK_MS it wakes for a moment, says "still asleep" and listens.
 *  Tapping the display makes it send wake-up messages until the wand hears
 *  one (up to ~5 s). To test quickly: set IDLE_BEFORE_SLEEP_MS to 20000,
 *  then type d.
 *  Unplug or reset the XIAO to test NO SIGNAL / WAND DISCONNECTED.
 *
 *  BATTERY SAVING (POWER_MODE below). Sends 2 packets a second.
 *    0  Always on      radio listening the whole time       ~90 mA
 *    1  Radio sleep    radio off between packets, CPU 80 MHz ~20-30 mA (estimate)
 *    2  Light sleep    radio fully stopped and the chip       ~5-10 mA (estimate)
 *                      light-sleeps between packets
 *  Mode 2 notes: Espressif requires Wi-Fi to be stopped before light sleep, so
 *  the radio is restarted for every packet. The USB connection also drops
 *  while the chip sleeps, so for the first AWAKE_AFTER_BOOT_MS after a reset
 *  the wand stays fully awake: Serial Monitor and uploads work normally then.
 *  After that, to upload: press R (reset) on the XIAO, then click Upload
 *  within the window, or hold B while plugging in.
 *  Use mode 0 or 1 when you want Serial Monitor / scene locking all the time.
 *
 *  Arduino IDE: Board "XIAO_ESP32C3", esp32 core 3.x, USB CDC On Boot: Enabled.
 *  Library: "Adafruit AS7341" (Library Manager; it also installs Adafruit BusIO).
 * ============================================================================
 */

#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <esp_sleep.h>
#include <math.h>
#include <Wire.h>
#include <Adafruit_AS7341.h>

// ─── Settings ────────────────────────────────────────────────────────────────
#define MAIN_WAND            1
#define SPARE_WAND           2
#define WAND_ID              MAIN_WAND   // MAIN_WAND (wand 1) or SPARE_WAND. Picks
                                    // this wand's sensor correction below, and
                                    // the display uses it to pick this wand's
                                    // calibration
#define WAND_NAME            (WAND_ID == SPARE_WAND ? "spare wand" : "wand 1")
#define WIFI_CHANNEL         1      // must match WIFI_CHANNEL on the display
#define SEND_INTERVAL_MS     500    // 2 packets a second
#define POWER_MODE           0      // 0 always on, 1 radio sleep, 2 light sleep
                                    // (0 while debugging: Serial stays connected)
#define RADIO_DEBUG          1      // 1 = print the reason any radio step fails
#define AWAKE_AFTER_BOOT_MS  15000  // mode 2: stay awake this long after reset
#define USE_DUMMY_DATA       0      // 0 = real AS7341 sensors, 1 = simulated readings
#define SCENE_SECONDS        6      // dummy data: how long each scene runs
#define NOISE_PERCENT        1.5f   // dummy data: random noise added to every reading

// ─── Sensors ─────────────────────────────────────────────────────────────────
#define I2C_SDA              D4     // XIAO ESP32C3 I2C pins (GPIO6 / GPIO7)
#define I2C_SCL              D5
#define USE_MUX              1      // 1 = sensors behind a TCA9548A, 0 = one sensor direct
#define MUX_ADDR             0x70   // TCA9548A address (A0-A2 low)
#define NUM_SENSORS          3      // 1-3
static const uint8_t SENSOR_MUX_CH[NUM_SENSORS] = {0, 1, 2};   // mux channel of each

#define SENS_ATIME           29     // integration = (ATIME+1) x (ASTEP+1) x 2.78 us
#define SENS_ASTEP           599    //   = 50 ms, full scale 18000 counts
#define GAIN_START           7      // 0 = 0.5x, 1 = 1x ... 7 = 64x ... 10 = 512x
#define GAIN_UP_BELOW        0.10f  // brightest channel under 10 % of full scale: more gain
#define GAIN_DOWN_ABOVE      0.85f  // over 85 %: less gain
#define READ_TIMEOUT_MS      400    // a sensor taking longer than this = not answering

// Per-sensor channel correction. Each AS7341's filters differ slightly, so the
// three sensors disagreed by up to ~400 K on cool white. Every channel is
// divided by these before the sensors are averaged (and before the sensor
// spread / MISMATCH check), which brings the spread down to ~60 K.
// Worked out from the calibration captures (CALRAW lines); the overall
// average is unchanged, so the display's calibration table still applies.
// The numbers belong to the PHYSICAL sensors of ONE wand, on each mux
// channel, so each wand has its own table, picked by WAND_ID. If a sensor is
// replaced or moved to another channel, set that wand's USE_SENSOR_GAINS to 0
// until they're recalculated from new CALRAW captures.
// Order: F1 F2 F3 F4 Clear NIR F5 F6 F7 F8 Clear NIR (the AS7341 read order)
#if WAND_ID == MAIN_WAND
// Wand 1: from its 7 calibration captures, 2026-12-04/07
#define USE_SENSOR_GAINS     1
static const float SENSOR_GAIN[3][12] = {
  {0.9811f, 0.9486f, 0.9801f, 1.0046f, 0.9785f, 0.9610f, 1.0181f, 1.0053f, 1.0528f, 1.0095f, 0.9785f, 0.9610f},  // sensor 1 (mux ch 0)
  {0.9914f, 1.0260f, 1.0079f, 0.9988f, 1.0034f, 0.9701f, 0.9928f, 0.9970f, 0.9959f, 0.9902f, 1.0034f, 0.9701f},  // sensor 2 (mux ch 1)
  {1.0271f, 1.0255f, 1.0120f, 0.9965f, 1.0178f, 1.0671f, 0.9894f, 0.9977f, 0.9520f, 0.9998f, 1.0178f, 1.0671f},  // sensor 3 (mux ch 2)
};
#elif WAND_ID == SPARE_WAND
// Spare wand: from its 7 calibration captures, 2026-12-18. Sensor spread
// on those lights: up to 681 K before, 10-40 K after (166 K on the 5413 K
// light, tested leaving each light out)
#define USE_SENSOR_GAINS     1
static const float SENSOR_GAIN[3][12] = {
  {0.9598f, 0.9504f, 0.9583f, 0.9959f, 0.8565f, 1.0279f, 1.0091f, 1.0257f, 1.0487f, 1.0521f, 0.8565f, 1.0282f},  // sensor 1 (mux ch 0)
  {1.0061f, 1.0039f, 0.9982f, 1.0004f, 1.0466f, 0.9329f, 1.0073f, 0.9955f, 0.9876f, 1.0011f, 1.0466f, 0.9328f},  // sensor 2 (mux ch 1)
  {1.0347f, 1.0470f, 1.0444f, 1.0040f, 1.1018f, 1.0367f, 0.9835f, 0.9785f, 0.9623f, 0.9456f, 1.1018f, 1.0366f},  // sensor 3 (mux ch 2)
};
#else
#error "WAND_ID must be MAIN_WAND or SPARE_WAND (add a SENSOR_GAIN table for a new wand)"
#endif
#define SENSOR_RETRY_MS      5000   // re-try a missing sensor this often

// ─── Deep sleep when idle (any POWER_MODE) ──────────────────────────────────
#define DEEP_SLEEP_ENABLED   1
#define IDLE_BEFORE_SLEEP_MS 300000UL // 5 min of low light with no change
#if USE_DUMMY_DATA
#define LOW_LIGHT_CLEAR      300      // dummy: Clear channel below this = lights off
#else
#define LOW_LIGHT_CLEAR      1500     // Clear below this at the HIGHEST gain (512x) =
                                      // lights off / wand put away. Watch the Serial
                                      // "clear" value in the dark to tune it.
#endif
#define STABLE_PERCENT       10       // a channel changing more than this % ...
#define STABLE_MIN_COUNTS    30       // ... and more than this many counts = moved
#define SLEEP_CHECK_MS       5000     // asleep: wake this often to check for a tap
                                      // (must match WAND_SLEEP_CHECK_MS on the display)
#define WAKE_LISTEN_MS       80       // how long each check listens for the display

// ─── Packets: MUST be identical in Spectral_Display.ino ─────────────────────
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

// Kept through deep sleep (RTC memory)
RTC_DATA_ATTR static bool rtc_asleep       = false;
RTC_DATA_ATTR static int  rtc_locked_scene = 0;

// Channel order (same as the CH[] table on the display):
//   0-7 = F1-F8 (415 445 480 515 555 590 630 680 nm), 8 = Clear, 9 = NIR, 10 = status
enum { F1, F2, F3, F4, F5, F6, F7, F8, CLEAR, NIR, STATUS_CH };

// Channel 10 = wand status for the display (must match Spectral_Display.ino):
//   bit 15 = 1 (status present), bits 12-14 = sensors that DISAGREE with the
//   others (mismatch), bits 8-11 = gain (0 = 0.5x ... 10 = 512x),
//   bits 4-6 = sensors fitted, bits 0-2 = sensors that answered
#define FITTED_MASK ((uint8_t)((1 << NUM_SENSORS) - 1))

// AS7341 filters (datasheet DS000504): peak nm, FWHM nm, and relative channel
// sensitivity derived from the datasheet's warm-white 2700K test counts
static const float BAND_NM[8]   = {415, 445, 480, 515, 555, 590, 630, 680};
static const float BAND_FWHM[8] = { 26,  30,  36,  39,  39,  40,  50,  52};
static const float BAND_RESP[8] = {1.00000f, 0.09308f, 0.22615f, 0.18445f,
                                   0.15281f, 0.15632f, 0.20224f, 0.47603f};

// ─────────────────────────────────────────────────────────────────────────────
static uint8_t        broadcast_addr[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
static struct_message pkt;
static uint32_t       last_send_ms = 0;
static uint32_t       sent_ok = 0, send_fail = 0;
static int            locked_scene = 0;     // 0 = auto-cycle, 1-9 = locked
static bool           radio_running = false;
static volatile bool  tx_done = false;      // set by the send callback


#if USE_DUMMY_DATA
// ═════════════════════════════════════════════════════════════════════════════
//  Dummy spectrum model
// ═════════════════════════════════════════════════════════════════════════════

// White LED model: blue chip + green phosphor + red phosphor (all Gaussian, FWHM in nm)
struct Scene {
  const char *name;
  float blue_nm, blue_amp;               // blue chip (FWHM 20 nm)
  float grn_amp, grn_nm, grn_fwhm;       // green/yellow phosphor
  float red_amp, red_nm, red_fwhm;       // red phosphor (or red LED)
  float nir_frac;                        // NIR counts as a fraction of F1-F8 total
  float gain;                            // scales the brightest channel to ~20000
  int   true_cct;                        // what the display should read
};

static const Scene SCENES[] = {
  { "Warm white 2700K", 450, 0.79629f, 1.000f, 555, 95, 1.57654f, 625, 75, 0.024f, 1214.98f, 2700 },
  { "Warm white 3000K", 450, 0.91549f, 1.000f, 560, 95, 1.09510f, 630, 75, 0.024f, 1570.07f, 3000 },
  { "Neutral 4000K",    450, 1.41551f, 1.000f, 550, 95, 0.88532f, 630, 75, 0.020f, 2005.67f, 4000 },
  { "Daylight 5000K",   450, 1.81819f, 1.000f, 550, 95, 0.65990f, 635, 75, 0.018f, 2530.79f, 5000 },
  { "Cool white 6500K", 450, 2.27726f, 1.000f, 545, 95, 0.62147f, 640, 75, 0.016f, 2435.61f, 6500 },
  { "3000K green tint", 450, 0.58290f, 1.000f, 560, 95, 1.00958f, 630, 75, 0.024f, 1670.51f, 3000 },
  { "Brightness sweep", 450, 1.41551f, 1.000f, 550, 95, 0.88532f, 630, 75, 0.020f, 2005.67f, 4000 },
  { "Saturation test",  450, 2.27726f, 1.000f, 545, 95, 0.62147f, 640, 75, 0.016f, 10960.2f, 6500 },
  { "Red LED 630nm",    450, 0.00000f, 0.000f, 555, 95, 1.00000f, 630, 18, 0.010f, 5485.55f, 0    },
  { "Dark (lights off)",450, 1.41551f, 1.000f, 550, 95, 0.88532f, 630, 75, 0.020f, 1.5f,     0    },
};
static const int NUM_SCENES = sizeof(SCENES) / sizeof(SCENES[0]);

static float gauss(float x, float mu, float fwhm) {
  float d = (x - mu) / (fwhm / 2.3548f);
  return expf(-0.5f * d * d);
}

static float noise() {                       // +/- NOISE_PERCENT
  return 1.0f + ((float)random(-1000, 1001) / 1000.0f) * (NOISE_PERCENT / 100.0f);
}

static uint16_t clip16(float v) {
  if (v < 0) return 0;
  if (v > 65535.0f) return 65535;
  return (uint16_t)v;
}

// Simulated noise-free counts for a scene: integrate spectrum x filter, 380-780 nm
static void scene_counts(const Scene &sc, float counts[8]) {
  for (int b = 0; b < 8; b++) counts[b] = 0;
  for (int nm = 380; nm <= 780; nm++) {
    float x = (float)nm;
    float s = sc.blue_amp * gauss(x, sc.blue_nm, 20)
            + sc.grn_amp  * gauss(x, sc.grn_nm, sc.grn_fwhm)
            + sc.red_amp  * gauss(x, sc.red_nm, sc.red_fwhm);
    for (int b = 0; b < 8; b++) counts[b] += s * gauss(x, BAND_NM[b], BAND_FWHM[b]);
  }
  for (int b = 0; b < 8; b++) counts[b] *= BAND_RESP[b] * sc.gain;
}

// Fill out[] with readings for the given scene (index 0-based)
static void make_dummy_reading(int s, uint32_t now, uint16_t out[NUM_CH]) {
  static float cache[NUM_SCENES][8];          // spectra only need integrating once
  static bool  cached[NUM_SCENES] = {false};
  if (!cached[s]) { scene_counts(SCENES[s], cache[s]); cached[s] = true; }

  // Scene 7: brightness ramps between 0.5% and 100% over ~8 s
  float scale = 1.0f;
  if (s == 6) scale = 0.005f + 0.995f * (0.5f - 0.5f * cosf(now / 1300.0f));

  float sum = 0;
  for (int b = 0; b < 8; b++) {
    float c = cache[s][b] * scale * noise();
    out[b] = clip16(c);
    sum += c;
  }
  out[CLEAR] = clip16(sum * 0.379f * noise());               // ratio from datasheet
  out[NIR]   = clip16(sum * SCENES[s].nir_frac * noise());
  out[STATUS_CH] = 0;                                           // set by the caller
}


#endif  // USE_DUMMY_DATA

// ═════════════════════════════════════════════════════════════════════════════
//  Radio (ESP-NOW) start / stop
// ═════════════════════════════════════════════════════════════════════════════

static volatile bool wake_heard = false;    // display sent CTRL_WAKE
static volatile bool sleep_asked = false;   // display sent CTRL_SLEEP (another wand is in use)
static bool wifi_stopped = false;           // true after radio_stop()
static uint32_t awake_window_ms = AWAKE_AFTER_BOOT_MS;  // 0 after a deep-sleep wake

// Runs in the Wi-Fi task once the packet has actually gone out
static volatile uint32_t cb_ok = 0, cb_fail = 0;  // send-callback results
static void on_sent(const esp_now_send_info_t *info, esp_now_send_status_t status) {
  if (status == ESP_NOW_SEND_SUCCESS) cb_ok = cb_ok + 1; else cb_fail = cb_fail + 1;
  tx_done = true;
}

// Print which radio step failed and why (e.g. ESP_ERR_WIFI_NOT_INIT)
static bool radio_ok(esp_err_t err, const char *step) {
  if (err == ESP_OK) return true;
#if RADIO_DEBUG
  Serial.printf("!! %s failed: %s (0x%X)\n", step, esp_err_to_name(err), (unsigned)err);
#endif
  return false;
}

// Runs in the Wi-Fi task: listens for the display's wake-up message, and for
// "go to sleep" (sent when the display is using the other wand)
static void on_recv(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
  if (len != (int)sizeof(ctrl_packet_t)) return;
  ctrl_packet_t c;
  memcpy(&c, data, sizeof(c));
  if (c.magic != CTRL_MAGIC) return;
  if (c.type == CTRL_WAKE && (c.wand_id == 0 || c.wand_id == WAND_ID))
    wake_heard = true;
  else if (c.type == CTRL_SLEEP && c.wand_id == WAND_ID)
    sleep_asked = true;
}

// Start Wi-Fi (if stopped), set the channel and bring up ESP-NOW + broadcast peer.
// listen = true keeps the receiver on (needed to hear the wake-up message).
static bool radio_start(bool listen) {
  if (wifi_stopped) {
    if (!radio_ok(esp_wifi_start(), "esp_wifi_start")) return false;
    wifi_stopped = false;
  }
  if (!radio_ok(esp_wifi_set_channel(WIFI_CHANNEL, WIFI_SECOND_CHAN_NONE),
                "esp_wifi_set_channel")) return false;
  if (!radio_ok(esp_now_init(), "esp_now_init")) return false;
  if (!radio_ok(esp_now_register_send_cb(on_sent), "register_send_cb")) return false;
  if (!radio_ok(esp_now_register_recv_cb(on_recv), "register_recv_cb")) return false;

  esp_now_peer_info_t peer = {};
  memcpy(peer.peer_addr, broadcast_addr, 6);
  peer.channel = 0;                                       // 0 = current channel
  peer.ifidx   = WIFI_IF_STA;
  peer.encrypt = false;
  esp_err_t e = esp_now_add_peer(&peer);
  if (e != ESP_ERR_ESPNOW_EXIST && !radio_ok(e, "esp_now_add_peer")) return false;

  if (listen || POWER_MODE == 0) {
    esp_wifi_set_ps(WIFI_PS_NONE);             // receiver always on: hears "go to sleep"
  } else if (POWER_MODE == 1) {
    // Radio sleep: the wand doesn't need to receive while measuring, so keep
    // the receiver off. Sending still wakes the radio automatically.
    esp_wifi_set_ps(WIFI_PS_MIN_MODEM);
    esp_wifi_connectionless_module_set_wake_interval(1000);
    esp_now_set_wake_window(0);
  }
  radio_running = true;
  return true;
}

// Fully stop the radio (required by Espressif before light or deep sleep)
static void radio_stop() {
  esp_now_deinit();
  esp_wifi_stop();
  wifi_stopped  = true;
  radio_running = false;
}

// Send a packet and wait until it has actually left the antenna
static bool send_and_wait(const void *data, size_t len) {
  tx_done = false;
  if (!radio_ok(esp_now_send(broadcast_addr, (const uint8_t *)data, len), "esp_now_send"))
    return false;
  uint32_t t0 = millis();
  while (!tx_done && millis() - t0 < 50) delay(1);
#if RADIO_DEBUG
  if (!tx_done) Serial.println("!! no send callback within 50 ms (radio not transmitting?)");
#endif
  return tx_done;
}

static void send_ctrl(uint8_t type) {
  ctrl_packet_t c = {CTRL_MAGIC, type, WAND_ID};
  send_and_wait(&c, sizeof(c));
}

static bool light_sleep_allowed() {
  return POWER_MODE == 2 && millis() > awake_window_ms;
}


static uint16_t make_status(uint8_t gain, uint8_t fitted, uint8_t ok) {
  return 0x8000 | ((gain & 0x0F) << 8) | ((fitted & 0x07) << 4) | (ok & 0x07);
}

#if !USE_DUMMY_DATA
// ═════════════════════════════════════════════════════════════════════════════
//  AS7341 sensors
// ═════════════════════════════════════════════════════════════════════════════

static const uint32_t FULL_SCALE =
    min((uint32_t)65535, (uint32_t)(SENS_ATIME + 1) * (uint32_t)(SENS_ASTEP + 1));

static Adafruit_AS7341 as7341[NUM_SENSORS];
static uint8_t  sens_ok_mask  = 0;            // sensors currently answering
static uint8_t  cur_gain      = GAIN_START;   // gain set on the sensors
static uint8_t  last_gain     = GAIN_START;   // gain of the last reading sent
static uint32_t last_peak     = 0;            // brightest channel of the last reading
static uint32_t last_retry_ms = 0;
static uint16_t last_raw[NUM_SENSORS][12];   // each sensor's last reading (for the spread print)

// Sensor i's reading of channel k (0-11, read order) with its correction
// applied. A clipped channel is left at full scale so it still shows as clipped.
static double corrected(int i, int k, double v) {
#if USE_SENSOR_GAINS
  if (i < 3 && v < FULL_SCALE - 1) return v / SENSOR_GAIN[i][k];
#endif
  return v;
}
static uint8_t  last_got      = 0;           // which sensors are in last_raw

static const char *GAIN_NAME[] = {"0.5x", "1x", "2x", "4x", "8x", "16x",
                                  "32x", "64x", "128x", "256x", "512x"};

static bool mux_select(uint8_t ch) {
#if USE_MUX
  Wire.beginTransmission(MUX_ADDR);
  Wire.write((uint8_t)(1 << ch));
  return Wire.endTransmission() == 0;
#else
  return true;
#endif
}

static void mux_off() {
#if USE_MUX
  Wire.beginTransmission(MUX_ADDR);
  Wire.write((uint8_t)0);
  Wire.endTransmission();
#endif
}

static bool sensor_init(int i) {
  if (!mux_select(SENSOR_MUX_CH[i])) return false;
  if (!as7341[i].begin(AS7341_I2CADDR_DEFAULT, &Wire)) return false;
  as7341[i].setATIME(SENS_ATIME);
  as7341[i].setASTEP(SENS_ASTEP);
  as7341[i].setGain((as7341_gain_t)cur_gain);
  as7341[i].enableLED(false);                 // the breakout's white LED stays off
  return true;
}

// Print every I2C device found: on the main bus, then on each mux channel.
// Tells you straight away if the mux is missing, a sensor is on the wrong
// channel, or nothing answers at all (wiring / pins).
static void i2c_scan() {
  auto list = [](const char *where) {
    int n = 0;
    Serial.printf("  %-16s", where);
    for (uint8_t a = 0x08; a < 0x78; a++) {
      Wire.beginTransmission(a);
      if (Wire.endTransmission() == 0) {
        Serial.printf(" 0x%02X%s", a, a == 0x39 ? "(AS7341)" : a == MUX_ADDR ? "(mux)" : "");
        n++;
      }
    }
    if (!n) Serial.print(" nothing");
    Serial.println();
  };
  Serial.printf("I2C scan (SDA pin %d, SCL pin %d):\n", (int)I2C_SDA, (int)I2C_SCL);
  Wire.beginTransmission(MUX_ADDR);
  bool mux = (Wire.endTransmission() == 0);
  if (mux) { Wire.beginTransmission(MUX_ADDR); Wire.write((uint8_t)0); Wire.endTransmission(); }
  list("main bus:");
  if (mux) {
    for (uint8_t ch = 0; ch < 8; ch++) {
      Wire.beginTransmission(MUX_ADDR);
      Wire.write((uint8_t)(1 << ch));
      Wire.endTransmission();
      char where[20];
      snprintf(where, sizeof(where), "mux channel %u:", ch);
      list(where);
    }
    Wire.beginTransmission(MUX_ADDR); Wire.write((uint8_t)0); Wire.endTransmission();
  }
}

// Start-up: find the mux and every sensor, print what was found
static void sensors_begin() {
  Wire.begin(I2C_SDA, I2C_SCL);
  Wire.setClock(100000);                       // scan at 100 kHz: works on long / weak wiring
  i2c_scan();
  Wire.setClock(400000);
#if USE_MUX
  Wire.beginTransmission(MUX_ADDR);
  bool mux = (Wire.endTransmission() == 0);
  Serial.printf("I2C mux (TCA9548A) at 0x%02X: %s\n", MUX_ADDR,
                mux ? "found" : "NOT FOUND - check SDA/SCL/3V3/GND and the address");
#endif
  sens_ok_mask = 0;
  for (int i = 0; i < NUM_SENSORS; i++) {
    bool ok = sensor_init(i);
    if (ok) sens_ok_mask |= (1 << i);
    Serial.printf("AS7341 #%d (mux channel %u): %s\n", i + 1, SENSOR_MUX_CH[i],
                  ok ? "OK" : "NOT FOUND");
  }
  Serial.printf("Integration %.1f ms x2, full scale %lu counts, start gain %s\n",
                (SENS_ATIME + 1) * (SENS_ASTEP + 1) * 2.78f / 1000.0f,
                (unsigned long)FULL_SCALE, GAIN_NAME[cur_gain]);
  last_retry_ms = millis();
}

// Missing sensors: try again every SENSOR_RETRY_MS (loose cable recovers)
static void sensors_retry() {
  if (sens_ok_mask == FITTED_MASK || millis() - last_retry_ms < SENSOR_RETRY_MS) return;
  last_retry_ms = millis();
  for (int i = 0; i < NUM_SENSORS; i++) {
    if (sens_ok_mask & (1 << i)) continue;
    if (sensor_init(i)) {
      sens_ok_mask |= (1 << i);
      Serial.printf(">> AS7341 #%d is back\n", i + 1);
    }
  }
}

static void set_gain_all(uint8_t g) {
  cur_gain = g;
  for (int i = 0; i < NUM_SENSORS; i++) {
    if (!(sens_ok_mask & (1 << i))) continue;
    if (mux_select(SENSOR_MUX_CH[i])) as7341[i].setGain((as7341_gain_t)g);
  }
}

// STATUS2 of the selected sensor: bit 4 = digital, bit 3 = analog saturation
static uint8_t read_status2() {
  Wire.beginTransmission(AS7341_I2CADDR_DEFAULT);
  Wire.write((uint8_t)AS7341_STATUS2);
  if (Wire.endTransmission(false) != 0) return 0;
  if (Wire.requestFrom((uint8_t)AS7341_I2CADDR_DEFAULT, (uint8_t)1) != 1) return 0;
  return Wire.read();
}

// One measurement on every working sensor, all integrating at the same time.
// raw[i] is in the library's order: F1 F2 F3 F4 Clear NIR F5 F6 F7 F8 Clear NIR.
// Returns the sensors that finished; a sensor that didn't is marked missing.
static uint8_t measure_all(uint16_t raw[NUM_SENSORS][12], bool *sat_flag) {
  uint8_t pending = 0, done = 0;
  *sat_flag = false;
  for (int i = 0; i < NUM_SENSORS; i++) {
    if (!(sens_ok_mask & (1 << i))) continue;
    if (mux_select(SENSOR_MUX_CH[i]) && as7341[i].startReading()) pending |= (1 << i);
  }
  uint32_t t0 = millis();
  while (pending && millis() - t0 < READ_TIMEOUT_MS) {
    delay(2);
    for (int i = 0; i < NUM_SENSORS; i++) {
      if (!(pending & (1 << i))) continue;
      if (!mux_select(SENSOR_MUX_CH[i])) continue;
      if (!as7341[i].checkReadingProgress()) continue;
      as7341[i].getAllChannels(raw[i]);
      if (read_status2() & 0x18) *sat_flag = true;        // ASAT digital / analog
      pending &= ~(1 << i);
      // All 0xFFFF = a dead bus, not light
      bool all_ff = true;
      for (int k = 0; k < 12; k++) if (raw[i][k] != 0xFFFF) all_ff = false;
      if (!all_ff) done |= (1 << i);
    }
  }
  uint8_t lost = sens_ok_mask & ~done;
  for (int i = 0; i < NUM_SENSORS; i++)
    if (lost & (1 << i)) Serial.printf(">> AS7341 #%d stopped answering\n", i + 1);
  sens_ok_mask = done;
  return done;
}

// Fill out[] with the averaged reading. Auto-ranges the gain first: up to 4
// tries, a reading taken at the wrong gain is thrown away.
static void read_sensors(uint16_t out[NUM_CH]) {
  sensors_retry();
  memset(out, 0, NUM_CH * sizeof(uint16_t));

  uint16_t raw[NUM_SENSORS][12];
  uint8_t  got = 0, data_gain = cur_gain;
  bool     sat = false;
  uint32_t peak = 0;

  for (int attempt = 0; attempt < 4 && sens_ok_mask; attempt++) {
    data_gain = cur_gain;
    got = measure_all(raw, &sat);
    if (!got) break;

    peak = 0;
    for (int i = 0; i < NUM_SENSORS; i++) {
      if (!(got & (1 << i))) continue;
      static const uint8_t SPECTRAL[] = {0, 1, 2, 3, 4, 6, 7, 8, 9, 10};  // F1-F8 + Clears
      for (uint8_t k : SPECTRAL) peak = max(peak, (uint32_t)raw[i][k]);
    }
    bool too_high = sat || peak > GAIN_DOWN_ABOVE * FULL_SCALE;
    bool too_low  = peak < GAIN_UP_BELOW * FULL_SCALE;

    if (too_high && cur_gain > 0) {
      bool hard = sat || peak >= FULL_SCALE - 1;               // clipped: step 4x
      set_gain_all(cur_gain >= 2 && hard ? cur_gain - 2 : cur_gain - 1);
      continue;
    }
    if (too_low && cur_gain < 10) {
      int steps = peak ? (int)floorf(log2f(0.4f * FULL_SCALE / (float)peak)) : 10;  // aim ~40 %
      steps = constrain(steps, 1, 10 - cur_gain);
      set_gain_all(cur_gain + steps);
      continue;
    }
    break;                                     // in range, or at a gain limit
  }

  if (got) {
    // Average the sensors (all at the same gain), each with its correction
    static const uint8_t SRC[8] = {0, 1, 2, 3, 6, 7, 8, 9};   // F1-F8 in read order
    double sum[10] = {0};
    int n = 0;
    for (int i = 0; i < NUM_SENSORS; i++) {
      if (!(got & (1 << i))) continue;
      const uint16_t *r = raw[i];
      for (int c = 0; c < 8; c++) sum[F1 + c] += corrected(i, SRC[c], r[SRC[c]]);
      sum[CLEAR] += (corrected(i, 4, r[4]) + corrected(i, 10, r[10])) / 2;
      sum[NIR]   += (corrected(i, 5, r[5]) + corrected(i, 11, r[11])) / 2;
      n++;
    }
    for (int c = 0; c < 10; c++) out[c] = (uint16_t)fmin(65534.0, sum[c] / n + 0.5);

    // Clipped: send 65535 so the display shows SATURATED, not a wrong CCT
    if (sat || peak >= FULL_SCALE - 1) {
      int brightest = F1;
      bool marked = false;
      for (int c = 0; c <= CLEAR; c++) {
        if (out[c] > out[brightest]) brightest = c;
        if (out[c] >= FULL_SCALE - 1) { out[c] = 65535; marked = true; }
      }
      if (!marked) out[brightest] = 65535;     // analog saturation below full scale
    }
  }
  last_gain = data_gain;
  last_peak = peak;
  last_got  = got;
  if (got) memcpy(last_raw, raw, sizeof(last_raw));
  out[STATUS_CH] = make_status(data_gain, FITTED_MASK, got);
}

// Before deep sleep: sensors to low power (setup() re-starts them on wake)
static void sensors_sleep() {
  for (int i = 0; i < NUM_SENSORS; i++) {
    if (!(sens_ok_mask & (1 << i))) continue;
    if (mux_select(SENSOR_MUX_CH[i])) as7341[i].powerEnable(false);
  }
  mux_off();
}

// ─── Sensor-to-sensor spread (Serial only) ──────────────────────────────────
// Same CCT maths as the display (uncalibrated), run on each sensor on its own.
// A sensor that's dirty, blocked or tilted shows up as the odd one out.
#define SPREAD_WARN_K    100    // a sensor this far from the others' median CCT
#define SPREAD_WARN_DUV  0.003f //   or Duv = MISMATCH (sent to the display)
#define SPREAD_WARN_PCT  15     // brightness this far off the average: Serial note only

// F1-F8 -> CIE XYZ: same matrix as Spectral_Display.ino (keep the two the same)
static const float XYZ_MATRIX[3][8] = {
  {+4.827035e-02f, +3.876908e+00f, +7.099804e-01f, -3.304249e-02f, +2.286100e+00f, +6.673965e+00f, +2.736744e+00f, -1.072854e-02f},
  {-2.003481e-02f, +4.783857e-01f, +2.310420e-01f, +3.329935e+00f, +6.165105e+00f, +4.243908e+00f, +1.049866e+00f, -6.105426e-03f},
  {+2.878717e-01f, +1.971823e+01f, +5.223836e+00f, -1.237180e+00f, +1.141298e+00f, -4.236220e-01f, +4.082031e-02f, -1.562346e-02f},
};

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


// CCT / Duv from one set of raw counts in read order (F1-F4 Clear NIR F5-F8 Clear NIR)
static bool raw_to_cct(const double r[12], double *T, double *D) {
  float f[8] = {(float)r[0], (float)r[1], (float)r[2], (float)r[3],
                (float)r[6], (float)r[7], (float)r[8], (float)r[9]};
  double xyz[3];
  counts_to_xyz(f, xyz);
  return xyz_to_cct(xyz, T, D);
}

// Results of the last comparison (filled by compute_spread)
static double  sp_T[NUM_SENSORS], sp_D[NUM_SENSORS], sp_Y[NUM_SENSORS];
static bool    sp_ok[NUM_SENSORS];
static double  sp_t_med = 0, sp_d_med = 0, sp_y_avg = 0;
static int     sp_n = 0;
static const char *sp_why = "";          // why there's nothing to compare

// Each sensor's own CCT / Duv / brightness, and the median of them.
// Returns the sensors whose CCT or Duv disagrees with the others (bit 0 = #1).
// Brightness alone isn't flagged: angle and distance change it, not the colour.
static uint8_t compute_spread() {
  sp_n = 0;
  if (!last_got)         { sp_why = "no sensor data";       return 0; }
  if (last_peak < 300)   { sp_why = "too dark to compare";  return 0; }
  if (last_peak >= FULL_SCALE - 1) { sp_why = "saturated";  return 0; }

  double ysum = 0;
  for (int i = 0; i < NUM_SENSORS; i++) {
    sp_ok[i] = false;
    if (!(last_got & (1 << i))) continue;
    double r[12];
    for (int c = 0; c < 12; c++) r[c] = corrected(i, c, last_raw[i][c]);
    if (!raw_to_cct(r, &sp_T[i], &sp_D[i])) continue;
    sp_Y[i] = (r[4] + r[10]) / 2;                          // Clear = brightness
    sp_ok[i] = true;
    ysum += sp_Y[i];
    sp_n++;
  }
  if (sp_n == 0) { sp_why = "no valid CCT"; return 0; }

  // Median CCT / Duv (robust to one bad sensor)
  double ts[NUM_SENSORS], ds[NUM_SENSORS];
  int m = 0;
  for (int i = 0; i < NUM_SENSORS; i++) if (sp_ok[i]) { ts[m] = sp_T[i]; ds[m] = sp_D[i]; m++; }
  for (int a = 0; a < m; a++) for (int b = a + 1; b < m; b++) {
    if (ts[b] < ts[a]) { double t = ts[a]; ts[a] = ts[b]; ts[b] = t; }
    if (ds[b] < ds[a]) { double t = ds[a]; ds[a] = ds[b]; ds[b] = t; }
  }
  sp_t_med = (m % 2) ? ts[m / 2] : (ts[m / 2 - 1] + ts[m / 2]) / 2;
  sp_d_med = (m % 2) ? ds[m / 2] : (ds[m / 2 - 1] + ds[m / 2]) / 2;
  sp_y_avg = ysum / sp_n;
  if (sp_n < 2) return 0;                                  // nothing to compare against

  uint8_t mask = 0;
  for (int i = 0; i < NUM_SENSORS; i++) {
    if (!sp_ok[i]) continue;
    if (fabs(sp_T[i] - sp_t_med) > SPREAD_WARN_K || fabs(sp_D[i] - sp_d_med) > SPREAD_WARN_DUV)
      mask |= (1 << i);
  }
  return mask;
}

static void print_sensor_spread() {
  uint8_t mask = compute_spread();
  if (sp_n == 0) { Serial.printf("  spread: %s\n", sp_why); return; }
  Serial.print("  sensors:");
  double tmin = 1e9, tmax = 0, dmin = 1, dmax = -1;
  for (int i = 0; i < NUM_SENSORS; i++) {
    if (!sp_ok[i]) { Serial.printf("  #%d ---", i + 1); continue; }
    int pct = (int)lround(100.0 * sp_Y[i] / sp_y_avg);
    const char *mark = (mask & (1 << i)) ? " << MISMATCH"
                     : abs(pct - 100) > SPREAD_WARN_PCT ? " (brightness)" : "";
    Serial.printf("  #%d %4.0f K %+.4f %3d%%%s", i + 1, sp_T[i], sp_D[i], pct, mark);
    tmin = fmin(tmin, sp_T[i]); tmax = fmax(tmax, sp_T[i]);
    dmin = fmin(dmin, sp_D[i]); dmax = fmax(dmax, sp_D[i]);
  }
  Serial.printf("  | spread %.0f K, Duv %.4f\n", tmax - tmin, dmax - dmin);
}

// ─── Calibration capture (Serial command "c") ───────────────────────────────
// Type   c                      -> capture the light under the wand
//   or   c 3000 0.0012          -> same, with the Everfine CCT and Duv in the line
// Takes CAL_READINGS back-to-back readings at one gain, checks they're steady,
// and prints the combined result (what the display calls "raw") and each
// sensor on its own, plus a CAL line to paste into the calibration sheet.
#define CAL_READINGS     16      // ~2 s
#define CAL_STEADY_K     15      // standard deviation of the CCT above this = not steady
#define CAL_STEADY_PCT   3       // or brightness wandering by more than this %

static int cal_count = 0;


static void cal_capture(float ef_cct, float ef_duv) {
  Serial.printf(">> Calibration capture, %s (sensor correction %s): hold the wand still...\n",
                WAND_ID == SPARE_WAND ? "SPARE WAND" : "WAND 1", USE_SENSOR_GAINS ? "on" : "off");
  uint16_t tmp[NUM_CH];
  read_sensors(tmp);                                       // settle the gain first
  if (!sens_ok_mask) { Serial.println("!! No sensors answering: capture cancelled"); return; }
  uint8_t fitted = sens_ok_mask;

  static double sum[NUM_SENSORS][12];
  memset(sum, 0, sizeof(sum));
  double t_sum = 0, t_sq = 0, y_min = 1e12, y_max = 0;
  int n = 0;
  uint16_t raw[NUM_SENSORS][12];

  for (int k = 0; k < CAL_READINGS; k++) {
    bool sat = false;
    uint8_t got = measure_all(raw, &sat);
    if (got != fitted) { Serial.println("!! A sensor dropped out: capture cancelled"); return; }
    if (sat) { Serial.println("!! Saturated: move the wand further from the light and try again"); return; }
    double comb[12] = {0};
    for (int i = 0; i < NUM_SENSORS; i++) {
      if (!(got & (1 << i))) continue;
      for (int c = 0; c < 12; c++) { sum[i][c] += raw[i][c]; comb[c] += corrected(i, c, raw[i][c]); }
    }
    double T, D;
    if (!raw_to_cct(comb, &T, &D)) { Serial.println("!! No valid CCT (too dark / not white)"); return; }
    t_sum += T; t_sq += T * T;
    double y = comb[4] + comb[10];
    y_min = fmin(y_min, y); y_max = fmax(y_max, y);
    n++;
  }

  // Combined (all sensors averaged, as the display sees it) and each sensor
  double comb[12] = {0}, Tc, Dc;
  int ns = 0;
  for (int i = 0; i < NUM_SENSORS; i++) {
    if (!(fitted & (1 << i))) continue;
    for (int c = 0; c < 12; c++) comb[c] += corrected(i, c, sum[i][c] / n);
    ns++;
  }
  for (int c = 0; c < 12; c++) comb[c] /= ns;
  raw_to_cct(comb, &Tc, &Dc);

  double sd = sqrt(fmax(0.0, t_sq / n - (t_sum / n) * (t_sum / n)));
  double y_pct = y_min > 0 ? 100.0 * (y_max - y_min) / y_min : 0;
  bool steady = sd <= CAL_STEADY_K && y_pct <= CAL_STEADY_PCT;
  cal_count++;

  Serial.printf("\n=== CAL #%d ===  gain %s, %d readings, %s (CCT sd %.0f K, brightness %.1f%%)\n",
                cal_count, GAIN_NAME[last_gain], n, steady ? "STEADY" : "NOT STEADY - repeat it", sd, y_pct);
  if (ef_cct > 0) Serial.printf("  Everfine:   %5.0f K  %+.4f\n", ef_cct, ef_duv);
  Serial.printf("  Combined:   %5.0f K  %+.4f   <- 'Probe raw' in the calibration sheet\n", Tc, Dc);
  double Ts[NUM_SENSORS] = {0}, Ds[NUM_SENSORS] = {0};
  for (int i = 0; i < NUM_SENSORS; i++) {
    if (!(fitted & (1 << i))) { Serial.printf("  Sensor %d:   ---\n", i + 1); continue; }
    double avg[12];
    for (int c = 0; c < 12; c++) avg[c] = corrected(i, c, sum[i][c] / n);
    raw_to_cct(avg, &Ts[i], &Ds[i]);
    Serial.printf("  Sensor %d:   %5.0f K  %+.4f   (%+.0f K from combined)\n", i + 1, Ts[i], Ds[i], Ts[i] - Tc);
  }

  // One line to paste: number, Everfine CCT, Duv, combined CCT, Duv, then each sensor
  Serial.printf("CAL,%d,%.0f,%.4f,%.0f,%.4f", cal_count, ef_cct, ef_duv, Tc, Dc);
  for (int i = 0; i < NUM_SENSORS; i++) Serial.printf(",%.0f,%.4f", Ts[i], Ds[i]);
  Serial.printf(",%s,%s\n", GAIN_NAME[last_gain], steady ? "steady" : "NOT_STEADY");

  // Averaged raw counts per sensor (F1 F2 F3 F4 Clear NIR F5 F6 F7 F8 Clear NIR),
  // WITHOUT the sensor correction, so SENSOR_GAIN and the colour matrix can be
  // recalculated from them later
  for (int i = 0; i < NUM_SENSORS; i++) {
    if (!(fitted & (1 << i))) continue;
    Serial.printf("CALRAW,%d,%d", cal_count, i + 1);
    for (int c = 0; c < 12; c++) Serial.printf(",%.1f", sum[i][c] / n);
    Serial.println();
  }
  Serial.println();
}

static char     cmd_line[40];
static int      cmd_len = 0;
static uint32_t cmd_last_ms = 0;

// Serial commands, one line at a time:  r = re-scan sensors,  c [cct] [duv] = calibration capture
static void handle_command(char *line) {
  while (*line == ' ') line++;
  if (line[0] == 'r' || line[0] == 'R') {
    Serial.println(">> Re-scanning sensors");
    sensors_begin();
  } else if (line[0] == 'c' || line[0] == 'C') {
    float cct = 0, duv = 0;
    sscanf(line + 1, "%f %f", &cct, &duv);
    cal_capture(cct, duv);
  } else if (line[0]) {
    Serial.println("Commands:  r = re-scan sensors   c = calibration capture   c 3000 0.0012 = with Everfine values");
  }
}
#endif  // !USE_DUMMY_DATA


// ═════════════════════════════════════════════════════════════════════════════
//  Deep sleep
// ═════════════════════════════════════════════════════════════════════════════

static void deep_sleep_now() {
  esp_sleep_enable_timer_wakeup((uint64_t)SLEEP_CHECK_MS * 1000ULL);
  esp_deep_sleep_start();
}

// Tell the display, then deep-sleep. Called after the idle timeout.
static void enter_deep_sleep(int locked_scene_now) {
  Serial.println(">> Deep-sleeping. Tap the display to wake.");
  Serial.flush();
  if (radio_running || radio_start(false)) {
    for (int i = 0; i < 3; i++) send_ctrl(CTRL_ASLEEP);    // 3x in case one is lost
  }
  radio_stop();
#if !USE_DUMMY_DATA
  sensors_sleep();
#endif
  rtc_asleep       = true;
  rtc_locked_scene = locked_scene_now;
  deep_sleep_now();
}

// Timer wake while asleep: say "still asleep", listen for a tap on the display.
// Returns only if the display asked us to wake up; otherwise sleeps again.
static void sleep_check() {
  setCpuFrequencyMhz(80);
  WiFi.mode(WIFI_STA);
  if (radio_start(true)) {
    wake_heard = false;
    send_ctrl(CTRL_ASLEEP);
    uint32_t t0 = millis();
    while (!wake_heard && millis() - t0 < WAKE_LISTEN_MS) delay(1);
  }
  if (!wake_heard) {
    radio_stop();
    deep_sleep_now();                      // nothing heard: back to sleep
  }
  rtc_asleep = false;                      // tapped: carry on as normal
}


// ═════════════════════════════════════════════════════════════════════════════
//  Setup / loop
// ═════════════════════════════════════════════════════════════════════════════

void setup() {
  // Woken by the sleep timer? Do the quick check first, before anything slow.
  bool woke_from_deep_sleep = rtc_asleep &&
                              esp_sleep_get_wakeup_cause() == ESP_SLEEP_WAKEUP_TIMER;
  if (woke_from_deep_sleep) {
    sleep_check();                         // only returns if the display woke us
    locked_scene    = rtc_locked_scene;
    awake_window_ms = 0;                   // no 15 s USB window after a tap-wake
  }
  rtc_asleep = false;

  Serial.begin(115200);
  if (!woke_from_deep_sleep) delay(1000);  // let the Serial Monitor attach
  Serial.println(woke_from_deep_sleep ? "\n>> Woken by the display"
                 : USE_DUMMY_DATA ? "\n=== SPECTRAL WAND (XIAO ESP32C3) - DUMMY DATA ==="
                                  : "\n=== SPECTRAL WAND (XIAO ESP32C3) - AS7341 ===");
#if !USE_DUMMY_DATA
  sensors_begin();
#endif

#if POWER_MODE >= 1
  setCpuFrequencyMhz(80);                  // lowest speed Wi-Fi allows; plenty here
#endif

  if (!woke_from_deep_sleep) {
    WiFi.mode(WIFI_STA);
    WiFi.disconnect();
  }
  Serial.print("Wand MAC: ");
  Serial.println(WiFi.macAddress());

  if (radio_running) radio_stop();         // restart in normal (non-listening) mode
  if (!radio_start(false)) {
    Serial.println("ESP-NOW start FAILED (reason above) - restarting in 3 s");
    delay(3000);
    ESP.restart();
  }

  uint8_t ch_now = 0; wifi_second_chan_t ch2;
  esp_wifi_get_channel(&ch_now, &ch2);
  Serial.printf("Radio up on channel %u (display must also be on %d)\n", ch_now, WIFI_CHANNEL);

  randomSeed(esp_random());
  static const char *MODE_NAME[] = {"always on", "radio sleep", "light sleep"};
  Serial.printf("Ready: %s, channel %d, %u-byte packets every %d ms, power mode %d (%s)\n",
                WAND_NAME, WIFI_CHANNEL, (unsigned)sizeof(struct_message), SEND_INTERVAL_MS,
                POWER_MODE, MODE_NAME[POWER_MODE]);
  Serial.println(USE_SENSOR_GAINS ? "Sensor correction: ON (this wand's SENSOR_GAIN table)"
                                  : "Sensor correction: OFF (not measured for this wand yet)");
#if POWER_MODE == 2
  if (awake_window_ms)
    Serial.printf("Staying fully awake for %lu s for uploads / Serial, then light-sleeping.\n",
                  (unsigned long)(awake_window_ms / 1000));
#endif
#if DEEP_SLEEP_ENABLED
  Serial.printf("Deep sleep after %lu s of low light with no change.\n",
                (unsigned long)(IDLE_BEFORE_SLEEP_MS / 1000));
#endif
#if USE_DUMMY_DATA
  Serial.println("Type 1-9 to lock a scene, d for dark, 0 to auto-cycle.");
#else
  Serial.println("Commands: r = re-scan sensors, c = calibration capture (c 3000 0.0012 = with Everfine values)");
#endif
}

// Low light + no significant change for IDLE_BEFORE_SLEEP_MS -> deep sleep
static void check_idle(uint32_t now, const uint16_t ch[NUM_CH]) {
#if DEEP_SLEEP_ENABLED
  static uint16_t ref[NUM_CH];
  static bool     tracking = false;
  static uint32_t idle_since = 0;

#if USE_DUMMY_DATA
  bool dark = ch[CLEAR] < LOW_LIGHT_CLEAR;
#else
  bool dark = (last_gain == 10 && ch[CLEAR] < LOW_LIGHT_CLEAR) ||   // dim even at max gain
              (ch[STATUS_CH] & 0x07) == 0;                           // or no sensor answering
#endif
  bool changed = false;
  if (tracking) {
    for (int i = 0; i < 10; i++) {                       // F1-F8, Clear, NIR
      int diff  = abs((int)ch[i] - (int)ref[i]);
      int limit = max(STABLE_MIN_COUNTS, (int)ref[i] * STABLE_PERCENT / 100);
      if (diff > limit) { changed = true; break; }
    }
  }
  if (!dark || changed || !tracking) {                   // (re)start the idle clock
    memcpy(ref, ch, sizeof(ref));
    tracking   = dark;
    idle_since = now;
    return;
  }
  if (now - idle_since >= IDLE_BEFORE_SLEEP_MS) {
    Serial.println(">> Low light and no change.");
    enter_deep_sleep(locked_scene);
  }
#endif
}

void loop() {
  // ── The display is using the other wand: go to sleep until called ────────
  if (sleep_asked) {
    sleep_asked = false;
    Serial.printf(">> The display is using another wand: %s going to sleep.\n", WAND_NAME);
    enter_deep_sleep(locked_scene);           // wakes only when the display calls this wand
  }

  // ── Serial commands: 0 = auto, 1-9 = lock scene, d = dark ─────────────────
#if !USE_DUMMY_DATA
  // A command with no line ending (Serial Monitor set to "No line ending"): run it after 300 ms
  if (cmd_len && millis() - cmd_last_ms > 300) {
    cmd_line[cmd_len] = 0;
    cmd_len = 0;
    handle_command(cmd_line);
  }
#endif
  while (Serial.available()) {
    char c = Serial.read();
#if !USE_DUMMY_DATA
    if (c == '\n' || c == '\r') {
      cmd_line[cmd_len] = 0;
      if (cmd_len) handle_command(cmd_line);
      cmd_len = 0;
    } else if (cmd_len < (int)sizeof(cmd_line) - 1) {
      cmd_line[cmd_len++] = c;
      cmd_last_ms = millis();
    }
#else
    int pick = -1;
    if (c >= '0' && c <= '9') pick = c - '0';
    if (c == 'd' || c == 'D') pick = 10;
    if (pick >= 0 && pick <= NUM_SCENES) {
      locked_scene = pick;
      if (locked_scene == 0) Serial.println(">> Auto-cycling scenes");
      else Serial.printf(">> Locked to scene %d: %s\n", locked_scene, SCENES[locked_scene - 1].name);
    }
#endif
  }

  // ── Wait for the next packet: light sleep (mode 2) or idle ────────────────
  uint32_t now = millis();
  uint32_t since = now - last_send_ms;
  if (since < SEND_INTERVAL_MS) {
    uint32_t wait_ms = SEND_INTERVAL_MS - since;
    if (light_sleep_allowed() && wait_ms > 5) {
      Serial.flush();
      esp_sleep_enable_timer_wakeup((uint64_t)wait_ms * 1000ULL);
      esp_light_sleep_start();             // millis() keeps counting through this
    } else {
      delay(wait_ms > 10 ? 10 : wait_ms);  // idle (CPU waits for interrupt)
    }
    return;
  }
  last_send_ms = now;

  // ── Build the packet ──────────────────────────────────────────────────────
  memset(&pkt, 0, sizeof(pkt));
  pkt.wand_id = WAND_ID;
#if USE_DUMMY_DATA
  int scene = locked_scene ? locked_scene - 1
                           : (now / (SCENE_SECONDS * 1000UL)) % NUM_SCENES;
  make_dummy_reading(scene, now, pkt.s1_channels);
  pkt.s1_channels[STATUS_CH] = make_status(GAIN_START, FITTED_MASK, FITTED_MASK);
#else
  read_sensors(pkt.s1_channels);           // ~110 ms (both halves, all sensors at once)
  if (NUM_SENSORS > 1)                     // sensors that disagree -> status bits 12-14
    pkt.s1_channels[STATUS_CH] |= (uint16_t)(compute_spread() & 0x07) << 12;
#endif

  // ── Radio up (mode 2 stops it between packets) ────────────────────────────
  if (!radio_running && !radio_start(false)) {
    send_fail++;
    radio_stop();                          // clean up, try again next time
    return;
  }

  // ── Send ──────────────────────────────────────────────────────────────────
  bool ok = send_and_wait(&pkt, sizeof(pkt));
  if (ok) sent_ok++; else send_fail++;

  // ── Once-a-second summary ─────────────────────────────────────────────────
  static uint32_t last_print = 0;
  if (now - last_print >= 1000) {
    last_print = now;
#if USE_DUMMY_DATA
    Serial.printf("[%d %-17s true %4d K] sent %lu fail %lu (cb ok %lu fail %lu) |",
                  scene + 1, SCENES[scene].name, SCENES[scene].true_cct,
                  (unsigned long)sent_ok, (unsigned long)send_fail,
                  (unsigned long)cb_ok, (unsigned long)cb_fail);
#else
    int n_ok = __builtin_popcount(pkt.s1_channels[STATUS_CH] & 0x07);
    Serial.printf("gain %-4s sensors %d/%d peak %5lu (%2lu%%) sent %lu fail %lu |",
                  GAIN_NAME[last_gain], n_ok, NUM_SENSORS, (unsigned long)last_peak,
                  (unsigned long)(last_peak * 100 / FULL_SCALE),
                  (unsigned long)sent_ok, (unsigned long)send_fail);
#endif
    for (int i = 0; i < STATUS_CH; i++) Serial.printf(" %u", pkt.s1_channels[i]);
    Serial.println(ok ? "" : "  << send error");
#if !USE_DUMMY_DATA
    if (NUM_SENSORS > 1) print_sensor_spread();
#endif
  }

  // ── Idle check (may deep-sleep), then radio down (mode 2) ─────────────────
  check_idle(now, pkt.s1_channels);
  if (light_sleep_allowed()) radio_stop();
}
