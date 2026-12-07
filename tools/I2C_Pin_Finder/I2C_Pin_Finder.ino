/*
 * I2C PIN FINDER  (Seeed XIAO ESP32C3)
 * Tries every pair of XIAO pins as SDA / SCL and lists any I2C devices that
 * answer. Use it to find which pins your PCB actually wires to the mux /
 * sensors. Takes about 10-20 s, then repeats every 30 s.
 *
 *   0x39 = AS7341 sensor   0x70-0x77 = TCA9548A mux
 *
 * Board: XIAO_ESP32C3, USB CDC On Boot: Enabled. Serial Monitor 115200.
 */
#include <Wire.h>

struct Pin { const char *name; int gpio; };
static const Pin PINS[] = {
  {"D0", 2}, {"D1", 3}, {"D2", 4}, {"D3", 5}, {"D4", 6}, {"D5", 7},
  {"D6", 21}, {"D7", 20}, {"D8", 8}, {"D9", 9}, {"D10", 10},
};
static const int N = sizeof(PINS) / sizeof(PINS[0]);

static void scan_all() {
  Serial.println("\n--- Trying every SDA / SCL pin pair ---");
  int hits = 0;
  for (int a = 0; a < N; a++) {
    for (int b = 0; b < N; b++) {
      if (a == b) continue;
      Wire.end();
      if (!Wire.begin(PINS[a].gpio, PINS[b].gpio, 100000)) continue;
      Wire.setTimeOut(5);
      char found[160] = "";
      int n = 0;
      for (uint8_t addr = 0x08; addr < 0x78; addr++) {
        Wire.beginTransmission(addr);
        if (Wire.endTransmission() == 0) {
          char one[24];
          snprintf(one, sizeof(one), " 0x%02X%s", addr,
                   addr == 0x39 ? "(AS7341)" : (addr >= 0x70 && addr <= 0x77) ? "(mux)" : "");
          strlcat(found, one, sizeof(found));
          n++;
        }
      }
      if (n > 0 && n < 40) {               // 40+ "devices" = a stuck line, not real
        Serial.printf("SDA = %-3s  SCL = %-3s  ->%s\n", PINS[a].name, PINS[b].name, found);
        hits++;
      }
    }
  }
  Wire.end();
  if (!hits) Serial.println("Nothing answered on ANY pin pair: check power to the mux/sensor, "
                            "GND, and the pull-up resistors on SDA/SCL.");
  Serial.println("--- Done. Use the SDA/SCL pair above in the wand sketch (I2C_SDA / I2C_SCL). ---");
}

void setup() {
  Serial.begin(115200);
  delay(1500);
  Serial.println("\n=== I2C PIN FINDER (XIAO ESP32C3) ===");
}

void loop() {
  scan_all();
  delay(30000);
}
