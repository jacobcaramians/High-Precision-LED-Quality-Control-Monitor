/*
 * CrowPanel 7.0 quick hardware check - no libraries needed.
 *  1. Turns the backlight on (GPIO2, per Elecrow's DIS08070H wiki)
 *  2. Scans the I2C bus (SDA 19, SCL 20) and prints every device found
 * Open Serial Monitor at 115200 and send me what it prints.
 */
#include <Wire.h>

void setup() {
  pinMode(2, OUTPUT);
  digitalWrite(2, HIGH);            // backlight on

  Serial.begin(115200);
  delay(2000);
  Serial.println("\n=== CrowPanel check ===");
  Serial.println("Backlight pin GPIO2 set HIGH - is the screen glowing?");

  Wire.begin(19, 20);
  int found = 0;
  for (uint8_t a = 1; a < 127; a++) {
    Wire.beginTransmission(a);
    if (Wire.endTransmission() == 0) {
      Serial.printf("I2C device at 0x%02X\n", a);
      found++;
    }
  }
  Serial.printf("%d I2C device(s) found\n", found);
}

void loop() {
  delay(3000);
  Serial.println("still running...");
}
