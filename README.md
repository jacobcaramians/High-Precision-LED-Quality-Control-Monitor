# High-Precision LED Quality Control Monitor

![ESP32-S3](https://img.shields.io/badge/ESP32--S3-Espressif-red)
![ESP32-C3](https://img.shields.io/badge/XIAO-ESP32C3-darkgreen)
![LVGL](https://img.shields.io/badge/LVGL-v8.4-blue)
![C++](https://img.shields.io/badge/Language-C++-green)
![License](https://img.shields.io/badge/License-MIT-lightgray)

A production-line tool for checking the colour temperature (CCT) and tint (Duv) of LED fittings, with a PASS / FAIL check against a target.

A wireless hand-held **wand** carries three AS7341 11-channel spectral sensors. It sends their readings over ESP-NOW to a 7" **CrowPanel ESP32-S3** touchscreen. The screen converts the spectrum to CIE XYZ, finds the CCT and Duv on the Planckian locus, applies a calibration made against an **Everfine** reference, and shows PASS or FAIL.

![PASS and FAIL screens, channels hidden, settings](docs/ui_overview.png)

---

## How it works

```
 WAND (XIAO ESP32C3, battery)                    DISPLAY (CrowPanel 7" ESP32-S3)
 ┌──────────────────────────────┐   ESP-NOW     ┌──────────────────────────────────────┐
 │ 3x AS7341 ─ TCA9548A mux ─ I2C│ ──────────▶  │ F1–F8 ─(3x8 matrix)─▶ XYZ ─▶ (u,v)     │
 │ auto-gain, 50 ms integration  │  2 packets/s │ ─▶ CCT + Duv (Krystek locus search)   │
 │ averages sensors, flags spread│              │ ─▶ calibration table ─▶ PASS / FAIL   │
 └──────────────────────────────┘              └──────────────────────────────────────┘
```

- **3 sensors, corrected and averaged.** Each sensor's channels are first divided by its own correction (`SENSOR_GAIN` in the wand sketch), so the three agree to about 60 K instead of up to 400 K. The wand also checks that the three agree. If one reads more than 100 K or 0.003 Duv away from the others, the display shows **SENSOR MISMATCH**. If one stops answering, it shows **SENSOR FAILED**.
- **Auto-gain** (0.5x – 512x) keeps the brightest channel between 10 % and 85 % of full scale. Saturated or too-dark readings show a message instead of a wrong number.
- **Steady MEASURE.** A measurement is only accepted when the reading stays steady: CCT within 60 K or 2 %, Duv within 0.003, brightness within 15 %. It gives up after 12 s.
- **Results can't be mistaken for the next test.** A result clears itself when the light changes, and the button changes to **MEASURE NEXT**.
- **Calibration is hardcoded** (`CCT_CAL_TABLE` in the display sketch), so operators can't change it from the screen.
- **A spare wand can be used.** Each wand sends its ID, and the display picks that wand's own calibration table. A button on the main screen switches between the wands, and if the wand in use goes quiet the display looks for the other one (see [Spare wand](#spare-wand)).

---

## Hardware

| Part | Notes |
|---|---|
| Elecrow CrowPanel 7.0" ESP32-S3 (800x480) | Display / receiver |
| Seeed XIAO ESP32C3 | Wand transmitter, with the external antenna fitted |
| 3x Adafruit AS7341 (4698) | All at 0x39, so they go through the mux |
| Adafruit TCA9548A mux (2717) | Address 0x70, sensors on channels 0, 1, 2 |
| 3.7 V LiPo, 1100 mAh, JST-PH (e.g. Core Electronics CE04377, 51x34x6 mm) | Charged by the XIAO from USB-C (red LED on = charging) |
| Custom I2C expander PCB + 3D-printed wand housing | See below. Housing CAD: `Testing chamber cct tester v2 new sensor.step` |

**Wand wiring (XIAO ESP32C3)**

| XIAO | Goes to |
|---|---|
| D4 (GPIO6) | SDA → TCA9548A |
| D5 (GPIO7) | SCL → TCA9548A |
| 3V3, GND | Mux and sensors |
| BAT+ / BAT− pads | LiPo. Check polarity: the XIAO has no reverse-polarity protection |

> Tip: if the mux doesn't answer, check that its header pins are actually soldered. On the 2717 breakout the plastic spacer can sit on top of the board and hide unsoldered pins.

PCB for the wand (XIAO, TCA9548A, three sensor sockets J1/J3/J4, battery socket JP1):

![PCB Design](CCT_Tester_I2C%20Expander/12C_expander_Board_for_CCT_Tester.png)

Schematic:

![Wiring Diagram](CCT_Tester_I2C%20Expander/12Cexpander_wiring_diagram_for_CCT_Tester.png)

---

## Firmware

| Folder | Board | What it is |
|---|---|---|
| `firmware/Spectral_Display/` | CrowPanel ESP32-S3 | Receiver, CCT/Duv maths, calibration, LVGL UI. Keep `cct_big_96.c` (the large-digit font) in the same folder as the `.ino`. |
| `firmware/Spectral_Wand_XIAO/` | XIAO ESP32C3 | Reads the sensors, auto-gain, sensor checks, ESP-NOW transmit, deep sleep. Set `WAND_ID` (`MAIN_WAND` or `SPARE_WAND`) before flashing. `USE_DUMMY_DATA 1` sends simulated readings for testing without sensors |

### Arduino IDE settings

**Display (CrowPanel):**
- Board: **ESP32S3 Dev Module**
- PSRAM: **OPI PSRAM**
- Flash Mode: **QIO 80 MHz**
- Flash Size: **4 MB**
- Partition Scheme: **Huge APP**
- USB CDC On Boot: **Disabled**. This is required, because the touch controller uses GPIO19/20, the USB pins.
- Libraries: **ESP32_Display_Panel** (CrowPanel 7.0 config), **lvgl 8.4.x**

**Wand (XIAO):**
- Board: **XIAO_ESP32C3**, esp32 core 3.x
- USB CDC On Boot: **Enabled**
- Library: **Adafruit AS7341** (also installs Adafruit BusIO)

> Switching boards in the IDE can reset these settings (especially PSRAM), so check them before each upload.

Both sketches use **ESP-NOW on Wi-Fi channel 1** (`WIFI_CHANNEL`, must match on both).

### Wand Serial Monitor (115200)

- Prints one status line a second: gain, sensors found, peak, and the spread between sensors.
- Commands:

| Command | Does |
|---|---|
| `r` | Re-scan the sensors |
| `c [cct] [duv]` | Calibration capture: 16 readings. Prints the combined and per-sensor CCT/Duv, whether the reading was steady, and `CAL` / `CALRAW` lines for the calibration sheet |

---

## Calibration

The XYZ matrix comes from the AS7341 filter curves. Each wand then has its own table that corrects the CCT against an Everfine reference (`CCT_CAL_TABLE` for wand 1, `CCT_CAL_TABLE_SPARE` for the spare wand):

```cpp
// firmware/Spectral_Display/Spectral_Display.ino
static const float CCT_CAL_TABLE[][4] = {
  // raw CCT, Everfine CCT, raw Duv, Everfine Duv
  {2000.0f, 1712.0f, 0.0f, 0.0f},
  ...
};
```

- **Two kinds of LED.** Production fittings are a mix of standard LEDs and red-heavy (higher-CRI) LEDs. With the same Everfine CCT, the AS7341 reads the red-heavy ones warmer, by up to about 150 K. No correction tested (separate tables, a red-content term, a refitted colour matrix) could tell the two kinds apart with the data so far.
- **Current calibration (2026-12-18):** one straight-line correction per wand, fitted to all the captures of both kinds of LED.

  | | Standard LEDs | Red-heavy LEDs |
  |---|---|---|
  | Wand 1 | 7 lights, within about ±60 K | not captured yet |
  | Spare wand | 5 lights, −21 to +73 K | 3 lights: −22, −86, −115 K |

  Leave-one-light-out testing puts the expected error at about ±90 K on standard LEDs and 0–140 K warm on red-heavy LEDs. **More red-heavy, production-type captures (on both wands) are what would improve this.**
- **Data:** `calibration/calibration_points.csv` (wand 1) and `calibration/spare_wand_points.csv` (spare wand, with the LED type of each light).
- **Calibration sheet:** `CCT Tester calibration sheet.xlsx` holds every capture for both wands (with LED type), the raw counts, and a **Firmware tables** sheet that turns each wand's offset and slope into the exact `CCT_CAL_TABLE` / `CCT_CAL_TABLE_SPARE` lines (cells B19 and B20) and checks every captured light against them. The yellow cells are this unit's values: **replace them with your own** captures.
- **Duv is not corrected.** The Duv columns are 0, because a Duv correction made it worse with this data. Expect AS7341 Duv to be good to about ±0.005, so use a Duv tolerance of about ±0.010, or judge on CCT only.
- **Sensor correction:** `SENSOR_GAIN` in the wand sketch (one table per wand) is calculated from the `CALRAW` lines of the captures. It belongs to the physical sensor on each mux channel. If a sensor is replaced or moved, set that wand's `USE_SENSOR_GAINS` to 0 until it's recalculated. `CALRAW` lines are always printed uncorrected for this reason.
- **To recalibrate:**
  1. Warm the lights up for 5 minutes, unplug the display (so it can't send the wand to sleep), hold the wand steady on each light and send `c <Everfine CCT> <Everfine Duv>` on the wand's Serial Monitor.
  2. Rebuild the wand's table from the `CAL` lines, update its `..._POINTS` count, and re-flash the display.

### Spare wand

Every set of AS7341s reads a little differently, so each wand has its own sensor correction and calibration table:

| | Wand sketch | Display sketch |
|---|---|---|
| Wand 1 | `#define WAND_ID MAIN_WAND`: its `SENSOR_GAIN` table | `CCT_CAL_TABLE` |
| Spare wand | `#define WAND_ID SPARE_WAND`: its own `SENSOR_GAIN` table | `CCT_CAL_TABLE_SPARE` |

- **Switching:** the **⇄ SPARE WAND** / **⇄ WAND 1** button in the top bar wakes the other wand and puts the current one to sleep. The display remembers which wand is in use after power-off.
- **Only one wand is used at a time.** If the other wand is also on, the display ignores its readings and sends it to sleep (**"Spare wand was also on: sending it to sleep"**). The wands have no power switch, so this is how the extra one is turned off.
- **Wand not detected:** if the wand in use goes quiet without saying it's going to sleep (flat battery, out of range), the display shows **WAND 1 NOT DETECTED** (or **SPARE WAND NOT DETECTED**), calls both wands, and switches to whichever answers. If none answers it searches again every 30 s, or on **SEARCH NOW**.
- A wand that goes to sleep normally (5 minutes in the dark) shows the usual sleep popup instead, and a tap wakes only the wand in use.
- The top bar shows which wand is in use (**WAND 1** / **SPARE WAND**), and **UNCALIBRATED** in orange if that wand has no table of its own. The `MEASURE` lines on the display's Serial Monitor end with `wand,1` or `wand,spare`.

![Wand not detected](docs/ui_not_detected.png)

---

## Operation

1. Switch the fittings on and let them **warm up for at least 5 minutes**: LED colour drifts while a fitting heats up. The display shows this reminder at power-up; tap **OK, GOT IT** to start (the time is `WARMUP_MINUTES` in the display sketch).
2. Turn the wand on. The display shows **WAND 1** (or **SPARE WAND**) with signal strength once packets arrive.
3. Pick the target CCT under **COUNTS**, or use **Use current reading** to take it from a reference fitting.
4. Put the wand flush on the fitting and press **MEASURE**. Hold it still until the result appears.
5. Read **PASS / FAIL**, then press **MEASURE NEXT** for the next fitting.
6. The gear icon opens the settings: CCT / Duv tolerance, counters, brightness, and dimming while the wand sleeps.
7. **SHOW / HIDE CHANNELS** switches between the spectrum view and a large-digit view.

The wand goes to sleep after a while in the dark. Tap the screen to wake it.

Warm-up reminder at power-up:

![Warm-up reminder](docs/ui_warmup.png)

| Fail result | One sensor missing |
|---|---|
| ![Fail](docs/ui_fail_result.png) | ![Sensor out](docs/ui_sensor_out.png) |

| Channels hidden | Settings |
|---|---|
| ![Big view](docs/ui_channels_hidden.png) | ![Settings](docs/ui_settings.png) |

---

## In-Field Use Case & Hardware

### 1. The CCT Tester in use
*The 3D-printed wand on the test bench with a fitting at the far end of the tube, and the CrowPanel display showing the reading.*
![CCT Tester in use](docs/CCT%20tester%20in%20use.jpg)

### 2. Custom 3D-printed housing
*The wand housing: the electronics box at the back (USB-C port on the side), the light-tight tube that sets the measuring distance, and the stand.*
![3D Printed Housing](docs/3D%20Printed%20housing.jpg)

---

## Possible next steps

- More red-heavy, production-type calibration captures on both wands, and a 6000–6500 K point
- Battery level on the display (voltage divider on A0)
- SD-card results log with job numbers
