#include <Wire.h>
#include "MAX30100_PulseOximeter.h"
#include <Adafruit_MPL3115A2.h>
#include <math.h>

// ---------- MAX30100 ----------
PulseOximeter pox;
uint32_t tsHeart = 0;

// ---------- MPL3115A2 ----------
Adafruit_MPL3115A2 pressureSensor;
uint32_t tsPressure = 0;

// ---------- IMU ----------
#define IMU_ADDR 0x6B
#define CTRL1_XL 0x10
#define CTRL2_G  0x11
#define OUTX_L_G 0x22
#define OUTX_L_A 0x28
#define MAG_ADDR 0x30

uint32_t tsIMU = 0;

// ---------- I2C HELPERS ----------
void writeReg(uint8_t addr, uint8_t reg, uint8_t val) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  Wire.write(val);
  Wire.endTransmission();
}

int16_t read16(uint8_t addr, uint8_t reg) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  Wire.endTransmission(false);
  Wire.requestFrom(addr, 2);

  int16_t val = Wire.read();
  val |= (Wire.read() << 8);
  return val;
}

// ---------- SETUP ----------
void setup() {
  Serial.begin(115200);
  Wire.begin(21, 22);
  Wire.setClock(100000);

  Serial.println("=== MULTI SENSOR SYSTEM START ===");

  // MAX30100
  if (!pox.begin()) {
    Serial.println("❌ MAX30100 FAIL");
    while (1);
  }
  Serial.println("✅ MAX30100 OK");

  // MPL3115A2
  if (!pressureSensor.begin()) {
    Serial.println("❌ MPL3115A2 FAIL");
    while (1);
  }
  Serial.println("✅ MPL3115A2 OK");

  // IMU INIT
  writeReg(IMU_ADDR, CTRL1_XL, 0x40);
  writeReg(IMU_ADDR, CTRL2_G, 0x40);

  // MAG RESET
  writeReg(MAG_ADDR, 0x09, 0x08);
  delay(1);
  writeReg(MAG_ADDR, 0x09, 0x10);
  delay(1);

  Serial.println("✅ IMU + MAG OK");
}

// ---------- LOOP ----------
void loop() {

  // MUST RUN FAST (IMPORTANT)
  pox.update();

  // ---------- HEART RATE ----------
  if (millis() - tsHeart > 1000) {
    Serial.print("❤️ HR: ");
    Serial.print(pox.getHeartRate());
    Serial.print(" bpm | SpO2: ");
    Serial.print(pox.getSpO2());
    Serial.println(" %");

    tsHeart = millis();
  }

  // ---------- PRESSURE SENSOR ----------
  if (millis() - tsPressure > 2000) {
    float altitude = pressureSensor.getAltitude();
    float pressure = pressureSensor.getPressure();
    float temp = pressureSensor.getTemperature();

    Serial.print("🌍 Alt: "); Serial.print(altitude);
    Serial.print(" m | Pressure: "); Serial.print(pressure);
    Serial.print(" Pa | Temp: "); Serial.println(temp);

    tsPressure = millis();
  }

  // ---------- IMU ----------
  if (millis() - tsIMU > 500) {

    int16_t ax = read16(IMU_ADDR, OUTX_L_A);
    int16_t ay = read16(IMU_ADDR, OUTX_L_A + 2);
    int16_t az = read16(IMU_ADDR, OUTX_L_A + 4);

    int16_t gx = read16(IMU_ADDR, OUTX_L_G);
    int16_t gy = read16(IMU_ADDR, OUTX_L_G + 2);
    int16_t gz = read16(IMU_ADDR, OUTX_L_G + 4);

    float ax_g = ax / 16384.0;
    float ay_g = ay / 16384.0;
    float az_g = az / 16384.0;

    float gx_dps = gx / 131.0;
    float gy_dps = gy / 131.0;
    float gz_dps = gz / 131.0;

    Serial.print("📌 Accel: ");
    Serial.print(ax_g); Serial.print(", ");
    Serial.print(ay_g); Serial.print(", ");
    Serial.println(az_g);

    Serial.print("🔄 Gyro: ");
    Serial.print(gx_dps); Serial.print(", ");
    Serial.print(gy_dps); Serial.print(", ");
    Serial.println(gz_dps);

    tsIMU = millis();
  }
}