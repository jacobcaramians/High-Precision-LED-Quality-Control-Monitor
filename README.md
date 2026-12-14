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
- **A spare wand can be used.** Each wand sends its ID, and the display picks that wand's own calibration table (see [Spare wand](#spare-wand)).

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
| `firmware/Spectral_Wand_XIAO/` | XIAO ESP32C3 | Reads the sensors, auto-gain, sensor checks, ESP-NOW transmit, deep sleep. Set `WAND_ID` (1 or 2) before flashing. `USE_DUMMY_DATA 1` sends simulated readings for testing without sensors |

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

The XYZ matrix comes from the AS7341 filter curves. A piecewise-linear table then corrects the CCT against an Everfine reference:

```cpp
// firmware/Spectral_Display/Spectral_Display.ino
static const float CCT_CAL_TABLE[][4] = {
  // raw CCT, Everfine CCT, raw Duv, Everfine Duv
  {2592.0f, 2281.0f, 0.0f, 0.0f},
  ...
};
```

- **Wand 1: 7 points, 2281 – 5413 K.** The raw readings are in `calibration/calibration_points.csv`.
- **Calibration sheet:** `CCT Tester calibration sheet.xlsx` holds the same points and builds the `CCT_CAL_POINTS` and `CCT_CAL_TABLE` lines for you (cells B2 and B3). The yellow cells are example values from this wand: **replace them with your own** captures.
- **Accuracy:** leave-one-out testing gives about **±70 K max (44 K rms)** for CCT.
- **Duv is not corrected.** The Duv columns are 0, because a Duv correction made it worse with this data. Expect AS7341 Duv to be good to about ±0.005, so use a Duv tolerance of about ±0.010, or judge on CCT only.
- **Sensor correction:** `SENSOR_GAIN` in the wand sketch was calculated from the `CALRAW` lines of the same 7 captures. It belongs to the physical sensor on each mux channel. If a sensor is replaced or moved, set `USE_SENSOR_GAINS` to 0 until it's recalculated. `CALRAW` lines are always printed uncorrected for this reason.
- **To recalibrate:**
  1. Hold the wand steady on each light and send `c <Everfine CCT> <Everfine Duv>` on the wand's Serial Monitor.
  2. Add the points to the table **in ascending raw-CCT order**, update `CCT_CAL_POINTS`, and re-flash the display.

### Spare wand

Every set of AS7341s reads a little differently, so each wand has its own sensor correction and calibration table:

| | Wand sketch | Display sketch |
|---|---|---|
| Wand 1 | `WAND_ID 1`: its `SENSOR_GAIN` table | `CCT_CAL_TABLE` |
| Wand 2 (spare) | `WAND_ID 2`: its own `SENSOR_GAIN` table (correction off until measured) | `CCT_CAL_TABLE_W2` (set `CCT_CAL_POINTS_W2` once filled in) |

- The display picks the table from the wand ID in each packet, so either wand works without re-flashing the display. When the wand changes it says **Now using wand N** and restarts the average.
- Until wand 2 is calibrated it uses wand 1's table, and the top bar shows **WAND 2 NOT CALIBRATED** in orange.
- To calibrate it, flash it with `WAND_ID 2` and capture the same lights with the `c` command. The `CALRAW` lines give its `SENSOR_GAIN` table, and the `CAL` lines its `CCT_CAL_TABLE_W2`.
- **Only switch on one wand at a time.** The display accepts either, so two wands on together would mix their readings.

---

## Operation

1. Switch the fittings on and let them **warm up for at least 5 minutes**: LED colour drifts while a fitting heats up. The display shows this reminder at power-up; tap **OK, GOT IT** to start (the time is `WARMUP_MINUTES` in the display sketch).
2. Turn the wand on. The display shows **WAND 1** (or **WAND 2** for the spare) with signal strength once packets arrive.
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

- A 6000–6500 K calibration point
- Calibrate the spare wand (wand 2)
- Battery level on the display (voltage divider on A0)
- SD-card results log with job numbers
