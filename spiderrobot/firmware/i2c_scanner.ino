#include <Wire.h>
void setup() {
  Serial.begin(115200);
  Wire.begin(21, 22);
}
void loop() {
  Serial.println("Scanning...");
  for (int i = 1; i < 127; i++) {
    Wire.beginTransmission(i);
    if (Wire.endTransmission() == 0)
      Serial.printf("Found: 0x%02X\n", i);
  }
  Serial.println("Scan finished!");
  delay(3000);
}
