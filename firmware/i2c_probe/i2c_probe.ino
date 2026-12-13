// Read-only I2C check: lists devices on the bus and dumps PCA9685 registers.
// Writes nothing to the PCA9685 registers, so no servo output changes. Mega I2C pins: SDA=20, SCL=21.
#include <Wire.h>

const uint8_t PCA = 0x40;

bool readRegs(uint8_t reg, uint8_t *buf, uint8_t n) {
  Wire.beginTransmission(PCA);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(PCA, n) != n) return false;
  for (uint8_t i = 0; i < n; i++) buf[i] = Wire.read();
  return true;
}

void setup() {
  Serial.begin(115200);
  Wire.begin();
  delay(200);
  Serial.println("SCAN_BEGIN");
  int found = 0;
  for (uint8_t a = 1; a < 127; a++) {
    Wire.beginTransmission(a);
    if (Wire.endTransmission() == 0) {
      Serial.print("FOUND 0x");
      if (a < 16) Serial.print('0');
      Serial.println(a, HEX);
      found++;
    }
  }
  Serial.print("COUNT ");
  Serial.println(found);

  uint8_t b[4];
  if (readRegs(0x00, b, 2)) {
    Serial.print("MODE1 0x"); Serial.print(b[0], HEX);
    Serial.print(" MODE2 0x"); Serial.println(b[1], HEX);
  }
  if (readRegs(0xFE, b, 1)) {
    Serial.print("PRESCALE "); Serial.print(b[0]);
    Serial.print(" (~"); Serial.print(25000000.0 / (4096.0 * (b[0] + 1))); Serial.println(" Hz @25MHz)");
  }
  // Each channel: ON_L, ON_H, OFF_L, OFF_H starting at 0x06. Bit4 of *_H = full on/off.
  for (uint8_t ch = 0; ch < 16; ch++) {
    if (!readRegs(0x06 + 4 * ch, b, 4)) { Serial.println("READ_FAIL"); break; }
    uint16_t on = ((b[1] & 0x0F) << 8) | b[0];
    uint16_t off = ((b[3] & 0x0F) << 8) | b[2];
    Serial.print("CH"); Serial.print(ch);
    Serial.print(" on="); Serial.print(on);
    Serial.print(" off="); Serial.print(off);
    if (b[1] & 0x10) Serial.print(" FULL_ON");
    if (b[3] & 0x10) Serial.print(" FULL_OFF");
    Serial.println();
  }
  Serial.println("SCAN_END");
}

void loop() {}
