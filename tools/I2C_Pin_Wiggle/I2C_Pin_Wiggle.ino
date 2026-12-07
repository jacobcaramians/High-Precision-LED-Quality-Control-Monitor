/*
 * I2C PIN WIGGLE TEST  (Seeed XIAO ESP32C3)
 * Drives D4 (SDA) and D5 (SCL) slowly so you can follow them with a multimeter
 * (DC volts, black probe on GND) all the way to the mux chip's legs.
 *
 *   Every 3 s the pins swap:  D4 = 3.3 V, D5 = 0 V   then   D4 = 0 V, D5 = 3.3 V
 *
 * Wherever the reading DOESN'T follow the Serial Monitor, the connection is
 * broken between there and the XIAO.
 *
 * Board: XIAO_ESP32C3, USB CDC On Boot: Enabled. Serial Monitor 115200.
 * Flash the wand sketch again afterwards.
 */
#define PIN_SDA D4
#define PIN_SCL D5

void setup() {
  Serial.begin(115200);
  delay(1500);
  Serial.println("\n=== I2C PIN WIGGLE TEST ===");
  pinMode(PIN_SDA, OUTPUT);
  pinMode(PIN_SCL, OUTPUT);
}

void loop() {
  static bool phase = false;
  phase = !phase;
  digitalWrite(PIN_SDA, phase ? HIGH : LOW);
  digitalWrite(PIN_SCL, phase ? LOW : HIGH);
  Serial.printf("SDA (D4) = %s    SCL (D5) = %s\n", phase ? "3.3 V" : "0 V  ", phase ? "0 V" : "3.3 V");
  delay(3000);
}
