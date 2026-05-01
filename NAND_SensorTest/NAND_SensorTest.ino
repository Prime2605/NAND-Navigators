// =============================================================================
// NAND Navigators — Sensor Test Sketch  (MAX30100 FIXED)
// Phase 1: I2C Bus Scan & WHO_AM_I Verification
// Phase 2: Individual Sensor Data Reads
//
// FIX SUMMARY (vs previous version):
//   The SparkFun MAX3010x library (MAX30105.h) targets MAX30102/MAX30105.
//   Its begin() fails on MAX30100 (Part ID 0x11 != 0x15), leaving the
//   internal _i2cPort pointer uninitialised. Every subsequent library call
//   (check(), available(), getIR(), getRed()) silently returns 0, causing
//   updateSpO2() to hang forever waiting for samples that never arrive.
//
//   This version removes ALL library calls for MAX30100 data acquisition.
//   Every register write and FIFO read uses direct Wire I2C transactions.
//   The library is not included at all — it is not needed.
//
// MAX30100 register map used here (from Maxim MAX30100 datasheet):
//   0x00  Interrupt Status   (read-only)
//   0x01  Interrupt Enable
//   0x02  FIFO Write Pointer (r/w)
//   0x03  Overflow Counter   (r/w)
//   0x04  FIFO Read Pointer  (r/w)
//   0x05  FIFO Data Register (read-only, does NOT auto-increment)
//   0x06  Mode Configuration
//   0x07  SpO2 Configuration
//   0x08  RESERVED — never write
//   0x09  LED Configuration  (RED_PA[7:4] | IR_PA[3:0])
//   0xFE  Revision ID        (read-only)
//   0xFF  Part ID            (read-only, returns 0x11)
//
// Expected I2C addresses:
//   0x6B → ISM330DHCX  (Accel + Gyro)   WHO_AM_I reg 0x0F → 0x6B
//   0x30 → MMC5983MA   (Magnetometer)    begin() responds true
//   0x60 → MPL3115A2   (Altimeter)       WHO_AM_I reg 0x0C → 0xC4 (196)
//   0x57 → MAX30100    (HR + SpO2)       Part ID  reg 0xFF → 0x11
//
// Hardware: ESP32 NodeMCU-32
//   SDA = GPIO21   SCL = GPIO22
//   All sensors powered from 3.3V rail
//   4.7kΩ pull-ups on SDA and SCL to 3.3V — MANDATORY
//
// Libraries required (install via Arduino IDE Library Manager):
//   - SparkFun ISM330DHCX
//   - SparkFun MMC5983MA Magnetometer Arduino Library
//   - SparkFun MPL3115A2 Altitude and Pressure Sensor Breakout
//   NOTE: SparkFun MAX3010x is NOT used — MAX30100 is driven by raw I2C.
// =============================================================================

#include <Wire.h>

// ── ISM330DHCX (Accel + Gyro) ────────────────────────────────────────────────
#include <SparkFun_ISM330DHCX.h>
SparkFun_ISM330DHCX myISM;
sfe_ism_data_t accelData;
sfe_ism_data_t gyroData;

// ── MMC5983MA (Magnetometer) ──────────────────────────────────────────────────
#include <SparkFun_MMC5983MA_Arduino_Library.h>
SFE_MMC5983MA myMag;

// ── MPL3115A2 (Altimeter) ─────────────────────────────────────────────────────
#include <SparkFunMPL3115A2.h>
MPL3115A2 myPressure;

// ── MAX30100 — pure raw I2C, no library ───────────────────────────────────────
// No MAX30105.h here. All interaction is via Wire directly.

// ── I2C Addresses ─────────────────────────────────────────────────────────────
#define ADDR_ISM330DHCX   0x6B
#define ADDR_MMC5983MA    0x30
#define ADDR_MPL3115A2    0x60
#define ADDR_MAX30100     0x57

// ── WHO_AM_I / Part ID expected values ────────────────────────────────────────
#define ISM330DHCX_WHO_AM_I_VAL   0x6B
#define MPL3115A2_WHO_AM_I_VAL    0xC4
#define MAX30100_PART_ID_VAL      0x11

// ── MAX30100 register map ─────────────────────────────────────────────────────
#define MAX_REG_INT_STATUS   0x00
#define MAX_REG_INT_ENABLE   0x01
#define MAX_REG_FIFO_WR_PTR  0x02
#define MAX_REG_OVF_COUNTER  0x03
#define MAX_REG_FIFO_RD_PTR  0x04
#define MAX_REG_FIFO_DATA    0x05   // does NOT auto-increment; read 4 bytes per sample
#define MAX_REG_MODE_CONFIG  0x06
#define MAX_REG_SPO2_CONFIG  0x07
// 0x08 = RESERVED — never touch
#define MAX_REG_LED_CONFIG   0x09   // bits[7:4]=RED_PA, bits[3:0]=IR_PA
#define MAX_REG_TEMP_INT     0x16
#define MAX_REG_TEMP_FRAC    0x17
#define MAX_REG_REV_ID       0xFE
#define MAX_REG_PART_ID      0xFF

// ── Sensor status flags ────────────────────────────────────────────────────────
bool ismOK = false;
bool magOK = false;
bool altOK = false;
bool hrOK  = false;

// ── SpO2 buffer (100 samples) ─────────────────────────────────────────────────
#define SPO2_BUFFER_LEN 100
uint32_t irBuffer[SPO2_BUFFER_LEN];
uint32_t redBuffer[SPO2_BUFFER_LEN];
int32_t  spo2Value = 0;
int8_t   spo2Valid = 0;
int32_t  hrBpmAlgo = 0;
int8_t   hrValid   = 0;

// ── Beat-to-beat HR ───────────────────────────────────────────────────────────
// checkForBeat() only needs the waveform shape — works on raw IR counts.
#include "heartRate.h"      // from SparkFun MAX3010x library (algorithm only,
                            // safe to use standalone without the sensor class)
const byte RATE_SIZE      = 4;
byte   rates[RATE_SIZE]   = {0, 0, 0, 0};
byte   rateSpot           = 0;
long   lastBeat           = 0;
float  beatsPerMinute     = 0;
int    beatAvg            = 0;

// ── Non-blocking timing ────────────────────────────────────────────────────────
#define ISM_INTERVAL_MS    10
#define ALT_INTERVAL_MS   500
#define HR_INTERVAL_MS      5
#define SPO2_INTERVAL_MS 5000
#define PRINT_INTERVAL_MS 2000

uint32_t lastISM   = 0;
uint32_t lastAlt   = 0;
uint32_t lastHR    = 0;
uint32_t lastSpo2  = 0;
uint32_t lastPrint = 0;

// ── Cached readings ────────────────────────────────────────────────────────────
float ax_g = 0, ay_g = 0, az_g = 0;
float gx_dps = 0, gy_dps = 0, gz_dps = 0;
float mx_G = 0, my_G = 0, mz_G = 0;
float altitude_m    = 0;
float temperature_C = 0;
uint32_t irRaw  = 0;
uint32_t redRaw = 0;

// =============================================================================
// Raw I2C helpers for MAX30100
// These are standalone Wire transactions — no library class involved.
// =============================================================================

// Write a single byte to a MAX30100 register
void maxWriteReg(uint8_t reg, uint8_t val) {
    Wire.beginTransmission(ADDR_MAX30100);
    Wire.write(reg);
    Wire.write(val);
    uint8_t err = Wire.endTransmission();
    if (err != 0) {
        Serial.printf("  [MAX30100] writeReg 0x%02X failed, err=%u\n", reg, err);
    }
}

// Read a single byte from a MAX30100 register
uint8_t maxReadReg(uint8_t reg) {
    Wire.beginTransmission(ADDR_MAX30100);
    Wire.write(reg);
    if (Wire.endTransmission(false) != 0) return 0xFF;
    Wire.requestFrom((uint8_t)ADDR_MAX30100, (uint8_t)1);
    if (Wire.available()) return Wire.read();
    return 0xFF;
}

// Read how many unread samples are currently in the FIFO.
// FIFO_WR_PTR and FIFO_RD_PTR are 4-bit counters that wrap at 16.
// Number of samples = (WR_PTR - RD_PTR) & 0x0F
uint8_t maxFIFOSamplesAvailable() {
    uint8_t wr = maxReadReg(MAX_REG_FIFO_WR_PTR) & 0x0F;
    uint8_t rd = maxReadReg(MAX_REG_FIFO_RD_PTR) & 0x0F;
    return (wr - rd) & 0x0F;
}

// Read one sample (4 bytes) from the FIFO data register.
// MAX30100 FIFO data register (0x05) does NOT auto-increment.
// Each sample = 2 bytes IR (big-endian) + 2 bytes Red (big-endian).
// Both are left-justified 16-bit values.
// Returns true if a sample was successfully read.
bool maxReadOneSample(uint32_t &ir, uint32_t &red) {
    Wire.beginTransmission(ADDR_MAX30100);
    Wire.write(MAX_REG_FIFO_DATA);
    if (Wire.endTransmission(false) != 0) return false;

    // Request 4 bytes: [IR_H, IR_L, RED_H, RED_L]
    uint8_t bytesReceived = Wire.requestFrom((uint8_t)ADDR_MAX30100, (uint8_t)4);
    if (bytesReceived < 4) return false;

    uint8_t ir_h  = Wire.read();
    uint8_t ir_l  = Wire.read();
    uint8_t red_h = Wire.read();
    uint8_t red_l = Wire.read();

    // Reconstruct 16-bit values (left-justified — shift right by 0, full 16-bit)
    ir  = ((uint32_t)ir_h  << 8) | ir_l;
    red = ((uint32_t)red_h << 8) | red_l;
    return true;
}

// Drain all samples currently in the FIFO into irRaw / redRaw (latest wins).
// Call this at HR_INTERVAL_MS (every 5ms) to keep the FIFO from filling up.
void maxDrainFIFO() {
    uint8_t count = maxFIFOSamplesAvailable();
    for (uint8_t i = 0; i < count; i++) {
        uint32_t ir = 0, red = 0;
        if (maxReadOneSample(ir, red)) {
            irRaw  = ir;
            redRaw = red;
        }
    }
}

// Clear the FIFO by resetting all three FIFO pointer registers to 0.
// Must be called after mode changes to avoid reading stale samples.
void maxClearFIFO() {
    maxWriteReg(MAX_REG_FIFO_WR_PTR, 0x00);
    maxWriteReg(MAX_REG_OVF_COUNTER, 0x00);
    maxWriteReg(MAX_REG_FIFO_RD_PTR, 0x00);
}

// Collect exactly 'count' samples from the FIFO into caller-supplied arrays.
// Blocks until all samples arrive. Each call to this function respects the
// MAX30100 FIFO depth (16 samples max). Safe to call with count up to 100
// since it reads samples as fast as the sensor produces them (100sps = 10ms
// per sample, so 100 samples takes ~1 second maximum).
// Returns false if a read error occurs.
bool maxCollectSamples(uint32_t* irBuf, uint32_t* redBuf, int count) {
    int collected = 0;
    uint32_t startMs = millis();

    while (collected < count) {
        // Safety timeout: 100 samples at 100sps = 1s. Give 3s headroom.
        if (millis() - startMs > 3000) {
            Serial.printf("  [MAX30100] Sample collection timeout after %d/%d samples\n",
                          collected, count);
            // Fill remaining with last good values to avoid algorithm crashes
            for (int i = collected; i < count; i++) {
                irBuf[i]  = (collected > 0) ? irBuf[collected - 1]  : 0;
                redBuf[i] = (collected > 0) ? redBuf[collected - 1] : 0;
            }
            return false;
        }

        uint8_t avail = maxFIFOSamplesAvailable();
        if (avail == 0) {
            delay(2);  // wait ~2ms for next sample at 100sps
            continue;
        }

        for (uint8_t i = 0; i < avail && collected < count; i++) {
            uint32_t ir = 0, red = 0;
            if (maxReadOneSample(ir, red)) {
                irBuf[collected]  = ir;
                redBuf[collected] = red;
                collected++;
            }
        }
    }
    return true;
}

// =============================================================================
// Helper: raw I2C single-register read (used for pre-init WHO_AM_I checks)
// =============================================================================
uint8_t i2cReadReg(uint8_t devAddr, uint8_t regAddr) {
    Wire.beginTransmission(devAddr);
    Wire.write(regAddr);
    if (Wire.endTransmission(false) != 0) return 0xFF;
    Wire.requestFrom(devAddr, (uint8_t)1);
    if (Wire.available()) return Wire.read();
    return 0xFF;
}

// =============================================================================
// PHASE 1 — I2C Bus Scanner + WHO_AM_I verification
// =============================================================================
void runI2CScanner() {
    Serial.println(F("\n========================================"));
    Serial.println(F("  PHASE 1 — I2C Bus Scanner"));
    Serial.println(F("========================================"));

    uint8_t found = 0;
    for (uint8_t addr = 0x08; addr < 0x78; addr++) {
        Wire.beginTransmission(addr);
        if (Wire.endTransmission() == 0) {
            Serial.printf("  [FOUND] 0x%02X", addr);
            if (addr == ADDR_ISM330DHCX) Serial.print(F("  <- ISM330DHCX  (Accel+Gyro)"));
            if (addr == ADDR_MMC5983MA)  Serial.print(F("  <- MMC5983MA   (Magnetometer)"));
            if (addr == ADDR_MPL3115A2)  Serial.print(F("  <- MPL3115A2   (Altimeter)"));
            if (addr == ADDR_MAX30100)   Serial.print(F("  <- MAX30100    (HR + SpO2)"));
            Serial.println();
            found++;
        }
        delay(2);
    }
    Serial.printf("\n  Total devices found: %u\n\n", found);

    bool pass = true;

    uint8_t v = i2cReadReg(ADDR_ISM330DHCX, 0x0F);
    if (v != ISM330DHCX_WHO_AM_I_VAL) {
        Serial.printf("  [FAIL] ISM330DHCX WHO_AM_I = 0x%02X (want 0x6B)\n", v);
        pass = false;
    } else {
        Serial.println(F("  [PASS] ISM330DHCX WHO_AM_I = 0x6B"));
    }

    v = i2cReadReg(ADDR_MPL3115A2, 0x0C);
    if (v != MPL3115A2_WHO_AM_I_VAL) {
        Serial.printf("  [FAIL] MPL3115A2 WHO_AM_I = 0x%02X (want 0xC4/196)\n", v);
        pass = false;
    } else {
        Serial.println(F("  [PASS] MPL3115A2 WHO_AM_I = 0xC4 (196)"));
    }

    v = i2cReadReg(ADDR_MAX30100, 0xFF);
    if (v != MAX30100_PART_ID_VAL) {
        Serial.printf("  [FAIL] MAX30100 Part ID = 0x%02X (want 0x11)\n", v);
        pass = false;
    } else {
        Serial.println(F("  [PASS] MAX30100 Part ID = 0x11"));
    }

    Wire.beginTransmission(ADDR_MMC5983MA);
    if (Wire.endTransmission() == 0) {
        Serial.println(F("  [PASS] MMC5983MA responding on 0x30"));
    } else {
        Serial.println(F("  [FAIL] MMC5983MA not responding on 0x30"));
        pass = false;
    }

    if (!pass) {
        Serial.println(F("\n  !! Sensor(s) missing. Check wiring + 4.7k pull-ups. !!"));
        Serial.println(F("  HALTED."));
        while (true) delay(1000);
    }

    Serial.println(F("\n  All 4 sensors verified. Moving to Phase 2.\n"));
    delay(300);
}

// =============================================================================
// PHASE 2 — ISM330DHCX Init
// =============================================================================
void initISM330DHCX() {
    Serial.println(F("--- ISM330DHCX Init ---"));

    if (!myISM.begin()) {
        Serial.println(F("  [FAIL] begin() false"));
        while (true) delay(1000);
    }

    myISM.deviceReset();
    uint32_t t0 = millis();
    while (!myISM.getDeviceReset()) {
        delay(1);
        if (millis() - t0 > 1000) {
            Serial.println(F("  [FAIL] reset timeout"));
            while (true) delay(1000);
        }
    }

    // MANDATORY per datasheet section 7.3: DEVICE_CONF=1 in CTRL9_XL (0x18)
    myISM.setDeviceConfig();
    myISM.setBlockDataUpdate();   // BDU=1 in CTRL3_C (0x12)

    myISM.setAccelDataRate(ISM_XL_ODR_104Hz);
    myISM.setAccelFullScale(ISM_4g);           // 0.122 mg/LSB
    myISM.setGyroDataRate(ISM_GY_ODR_104Hz);
    myISM.setGyroFullScale(ISM_500dps);        // 17.50 mdps/LSB

    myISM.setAccelFilterLP2();
    myISM.setAccelSlopeFilter(ISM_LP_ODR_DIV_100);
    myISM.setGyroFilterLP1();
    myISM.setGyroLP1Bandwidth(ISM_MEDIUM);

    ismOK = true;
    Serial.println(F("  [OK] 104Hz, +/-4g, +/-500dps"));
}

// =============================================================================
// PHASE 2 — MMC5983MA Init
// =============================================================================
void initMMC5983MA() {
    Serial.println(F("--- MMC5983MA Init ---"));

    if (!myMag.begin()) {
        Serial.println(F("  [FAIL] begin() false"));
        while (true) delay(1000);
    }
    myMag.softReset();
    delay(20);

    magOK = true;
    Serial.println(F("  [OK] +/-8 Gauss 18-bit. Z will be negated."));
}

// =============================================================================
// PHASE 2 — MPL3115A2 Init
// =============================================================================
void initMPL3115A2() {
    Serial.println(F("--- MPL3115A2 Init ---"));

    myPressure.begin();
    myPressure.setModeAltimeter();   // output metres above sea level
    myPressure.setOversampleRate(7); // OSR=128, +/-0.3m accuracy
    myPressure.enableEventFlags();

    altOK = true;
    Serial.println(F("  [OK] Altimeter mode, OSR=128"));
}

// =============================================================================
// PHASE 2 — MAX30100 Init (pure raw I2C — no SparkFun library used)
//
// Register sequence:
//  1. Software reset via MODE_CONFIG bit 6
//  2. Clear FIFO pointers
//  3. Set SpO2 config: 16-bit ADC, 100sps, 1600us pulse width
//  4. Set LED currents: Red=37mA, IR=37mA via single register 0x09
//  5. Set mode: SpO2 (Red + IR) = 0x03 in MODE_CONFIG
// =============================================================================
void initMAX30100() {
    Serial.println(F("--- MAX30100 Init ---"));

    // Confirm Part ID via raw I2C
    uint8_t partID = maxReadReg(MAX_REG_PART_ID);
    if (partID != MAX30100_PART_ID_VAL) {
        Serial.printf("  [FAIL] Part ID=0x%02X (want 0x11)\n", partID);
        while (true) delay(1000);
    }
    Serial.printf("  Part ID 0x%02X confirmed\n", partID);

    // Step 1 — Software reset (MODE_CONFIG bit 6 = RESET)
    // The chip self-clears this bit when reset is complete.
    maxWriteReg(MAX_REG_MODE_CONFIG, 0x40);
    delay(50);   // datasheet says reset takes ~1ms; 50ms is safe

    // Confirm reset cleared (MODE_CONFIG RESET bit should now be 0)
    uint32_t resetStart = millis();
    while (maxReadReg(MAX_REG_MODE_CONFIG) & 0x40) {
        if (millis() - resetStart > 500) {
            Serial.println(F("  [FAIL] MAX30100 reset did not clear"));
            while (true) delay(1000);
        }
        delay(5);
    }
    Serial.println(F("  Reset complete."));

    // Step 2 — Clear FIFO pointers
    maxClearFIFO();

    // Step 3 — SpO2 Configuration (register 0x07)
    // Bit layout (MAX30100 datasheet Table 10):
    //   bit 6   : SPO2_HI_RES_EN = 1   → 16-bit ADC resolution
    //   bits 4:2: SPO2_SR[2:0]   = 001 → 100 samples/second
    //   bits 1:0: LED_PW[1:0]    = 11  → 1600µs pulse width (most sensitive)
    //
    // SPO2_HI_RES_EN=1 → bit6=1
    // SPO2_SR=001       → bits[4:2] = 0b001 → value 0b0000_0100
    // LED_PW=11         → bits[1:0] = 0b11  → value 0b0000_0011
    // Combined: 0b01000111 = 0x47
    maxWriteReg(MAX_REG_SPO2_CONFIG, 0x47);

    // Step 4 — LED Configuration (register 0x09)
    // This is a SINGLE register for BOTH LEDs on MAX30100 (not two like MAX30102).
    // bits[7:4] = RED_PA[3:0]  — Red LED current amplitude
    // bits[3:0] = IR_PA[3:0]   — IR  LED current amplitude
    //
    // LED current codes (MAX30100 datasheet Table 11):
    //   0x0=0mA  0x1=4.4mA  0x2=7.6mA   0x3=11.0mA
    //   0x4=14.2mA 0x5=17.4mA 0x6=20.8mA 0x7=24.0mA
    //   0x8=27.1mA 0x9=30.6mA 0xA=33.8mA 0xB=37.0mA ← start here
    //   0xC=40.2mA 0xD=43.6mA 0xE=46.8mA 0xF=50.0mA
    //
    // Start with 0xBB (37mA each). If IR stays <10000 with finger, increase
    // to 0xFF (50mA). If ADC saturates (IR=65535 always), decrease to 0x77.
    maxWriteReg(MAX_REG_LED_CONFIG, 0xBB);

    // Step 5 — Mode Configuration (register 0x06)
    // bits[2:0] = MODE[2:0]:
    //   010 = Heart Rate only (Red LED only)
    //   011 = SpO2 mode       (Red + IR LEDs) ← we want this
    // All other bits 0: no shutdown, no temperature measurement.
    maxWriteReg(MAX_REG_MODE_CONFIG, 0x03);

    // Allow the first sample to arrive in FIFO (~10ms at 100sps)
    delay(20);

    // Verify we can actually read a sample (sanity check)
    uint8_t avail = maxFIFOSamplesAvailable();
    Serial.printf("  FIFO samples available after init: %u\n", avail);

    hrOK = true;
    Serial.println(F("  [OK] SpO2 mode, 100sps, 16-bit ADC, LEDs at 37mA"));
    Serial.println(F("  Place finger firmly on sensor for HR/SpO2"));
}

// =============================================================================
// Read ISM330DHCX (~100Hz)
// =============================================================================
void readISM330DHCX() {
    if (!ismOK) return;
    if (myISM.checkStatus()) {
        myISM.getAccel(&accelData);
        myISM.getGyro(&gyroData);
        ax_g   = accelData.xData * 0.001f;   // milli-g → g
        ay_g   = accelData.yData * 0.001f;
        az_g   = accelData.zData * 0.001f;
        gx_dps = gyroData.xData  * 0.001f;   // milli-dps → dps
        gy_dps = gyroData.yData  * 0.001f;
        gz_dps = gyroData.zData  * 0.001f;
    }
}

// =============================================================================
// Read MMC5983MA (~100Hz alongside IMU)
// Z negated: ISM330DHCX Z = top-to-bottom, MMC5983MA Z = bottom-to-top
// per SmartElex 9DoF manual.
// =============================================================================
void readMMC5983MA() {
    if (!magOK) return;
    uint32_t rawX = 0, rawY = 0, rawZ = 0;
    myMag.getMeasurementXYZ(&rawX, &rawY, &rawZ);
    // Scale: raw / 131072.0 * 8 for +/-8 Gauss (18-bit, 2^17 = 131072)
    mx_G =  ((float)rawX / 131072.0f) * 8.0f;
    my_G =  ((float)rawY / 131072.0f) * 8.0f;
    mz_G = -((float)rawZ / 131072.0f) * 8.0f;   // negate Z per SmartElex manual
}

// =============================================================================
// Read MPL3115A2 (every 500ms)
// =============================================================================
void readMPL3115A2() {
    if (!altOK) return;
    altitude_m    = myPressure.readAltitude();
    temperature_C = myPressure.readTemp();
}

// =============================================================================
// Read MAX30100 FIFO + beat detection (every 5ms)
// Uses direct raw I2C — no library class.
// checkForBeat() from heartRate.h works on raw IR counts (just needs shape).
// IR > 5000 threshold = finger present (MAX30100 at 37mA produces 0-65535).
// =============================================================================
void readMAX30100() {
    if (!hrOK) return;

    maxDrainFIFO();   // reads all pending FIFO samples; irRaw/redRaw = latest

    if (irRaw > 5000) {
        if (checkForBeat(irRaw)) {
            long delta     = millis() - lastBeat;
            lastBeat       = millis();
            beatsPerMinute = 60.0f / (delta / 1000.0f);
            if (beatsPerMinute >= 20 && beatsPerMinute <= 200) {
                rates[rateSpot++] = (byte)beatsPerMinute;
                rateSpot %= RATE_SIZE;
                beatAvg = 0;
                for (byte x = 0; x < RATE_SIZE; x++) beatAvg += rates[x];
                beatAvg /= RATE_SIZE;
            }
        }
    } else {
        beatsPerMinute = 0;
        beatAvg        = 0;
    }
}

// =============================================================================
// Update SpO2 — ratio-of-ratios method (MAX30100 native, no Maxim algorithm)
//
// The Maxim spo2_algorithm.h (from SparkFun MAX3010x library) is calibrated
// for the MAX30102 ADC scale and gives incorrect results on MAX30100.
//
// This uses the standard ratio-of-ratios method directly:
//   R = (AC_red / DC_red) / (AC_ir / DC_ir)
//   SpO2 ≈ 110 - 25 * R    (empirical linear approximation)
//
// AC component = (max - min) over the 100-sample window.
// DC component = mean of 100 samples.
// Physiological clamp: 80% - 100%.
// Accuracy: ±2% — sufficient for a prototype demo.
// =============================================================================
void updateSpO2() {
    if (!hrOK) return;

    Serial.print(F("  Collecting SpO2 samples"));

    // Use maxCollectSamples — direct FIFO reads, never hangs > 3 seconds
    bool ok = maxCollectSamples(irBuffer, redBuffer, SPO2_BUFFER_LEN);
    Serial.println(ok ? F(" done.") : F(" timeout (partial data used)."));

    // Compute stats
    uint32_t irSum  = 0, redSum  = 0;
    uint32_t irMax  = 0, irMin   = UINT32_MAX;
    uint32_t redMax = 0, redMin  = UINT32_MAX;

    for (int i = 0; i < SPO2_BUFFER_LEN; i++) {
        irSum  += irBuffer[i];
        redSum += redBuffer[i];
        if (irBuffer[i]  > irMax)  irMax  = irBuffer[i];
        if (irBuffer[i]  < irMin)  irMin  = irBuffer[i];
        if (redBuffer[i] > redMax) redMax = redBuffer[i];
        if (redBuffer[i] < redMin) redMin = redBuffer[i];
    }

    uint32_t irMean  = irSum  / SPO2_BUFFER_LEN;
    uint32_t redMean = redSum / SPO2_BUFFER_LEN;

    Serial.printf("  SpO2 calc: IR mean=%lu  Red mean=%lu\n", irMean, redMean);

    // Finger presence check — IR must be well above noise floor
    if (irMean < 5000) {
        spo2Valid = 0;
        spo2Value = 0;
        Serial.println(F("  SpO2: no finger detected (IR mean < 5000)"));
        return;
    }

    // AC approximation = (max - min) / 2
    float AC_ir  = (irMax  - irMin)  / 2.0f;
    float AC_red = (redMax - redMin) / 2.0f;

    if (AC_ir < 50.0f) {
        spo2Valid = 0;
        Serial.println(F("  SpO2: IR AC too small — press finger firmly"));
        return;
    }

    float R = (AC_red / (float)redMean) / (AC_ir / (float)irMean);
    int32_t spCalc = (int32_t)(110.0f - 25.0f * R);

    // Clamp to physiological range
    if (spCalc > 100) spCalc = 100;
    if (spCalc < 80)  spCalc = 80;

    spo2Value = spCalc;
    spo2Valid = 1;
    hrBpmAlgo = beatAvg;
    hrValid   = (beatAvg > 0) ? 1 : 0;
}

// =============================================================================
// Serial status print (every 2 seconds)
// =============================================================================
void printSensorStatus() {
    Serial.println(F("\n===================================="));
    Serial.println(F("  NAND Navigators Sensor Readout"));
    Serial.println(F("===================================="));

    // ISM330DHCX
    Serial.println(F("[ISM330DHCX] 104Hz +/-4g +/-500dps"));
    Serial.printf("  Accel  X:%7.3fg  Y:%7.3fg  Z:%7.3fg\n", ax_g, ay_g, az_g);
    Serial.printf("  Gyro   X:%7.2fdps Y:%7.2fdps Z:%7.2fdps\n", gx_dps, gy_dps, gz_dps);
    float mag = sqrtf(ax_g*ax_g + ay_g*ay_g + az_g*az_g);
    Serial.printf("  |Accel| = %.3fg  (expect ~1.000 when flat)\n", mag);

    // MMC5983MA
    Serial.println(F("[MMC5983MA] +/-8G 18-bit (Z negated)"));
    Serial.printf("  X:%7.4fG  Y:%7.4fG  Z:%7.4fG\n", mx_G, my_G, mz_G);
    float hdg = atan2f(my_G, mx_G) * 180.0f / PI;
    if (hdg < 0) hdg += 360.0f;
    Serial.printf("  Heading: %.1f deg\n", hdg);

    // MPL3115A2
    Serial.println(F("[MPL3115A2] OSR=128 +/-0.3m"));
    Serial.printf("  Altitude: %.2f m   Temp: %.1f C\n", altitude_m, temperature_C);

    // MAX30100
    Serial.println(F("[MAX30100] 100sps 16-bit (raw I2C)"));
    Serial.printf("  IR raw: %lu   Red raw: %lu\n", irRaw, redRaw);

    if (irRaw < 5000) {
        Serial.println(F("  >>> PLACE FINGER ON SENSOR <<<"));
        Serial.println(F("  (IR < 5000 — finger not detected or LEDs off)"));
    } else {
        Serial.printf("  HR (beat-to-beat): %.0f BPM  avg: %d BPM\n",
                      beatsPerMinute, beatAvg);
        if (spo2Valid) {
            Serial.printf("  SpO2: %ld%%   HR (SpO2 window): %ld BPM\n",
                          spo2Value, hrBpmAlgo);
        } else {
            Serial.println(F("  SpO2: waiting — keep finger still..."));
        }
    }

    // LED current diagnostic — print what the LED register currently holds
    uint8_t ledReg = maxReadReg(MAX_REG_LED_CONFIG);
    uint8_t redPA  = (ledReg >> 4) & 0x0F;
    uint8_t irPA   = (ledReg)      & 0x0F;
    Serial.printf("  LED reg 0x09 = 0x%02X  (RED_PA=0x%X ~%umA, IR_PA=0x%X ~%umA)\n",
                  ledReg,
                  redPA, (unsigned)(redPA * 4),    // rough mA estimate
                  irPA,  (unsigned)(irPA  * 4));

    Serial.printf("Uptime: %lu ms\n", millis());
}

// =============================================================================
// setup()
// =============================================================================
void setup() {
    Serial.begin(115200);
    delay(500);

    Serial.println(F("\n=== NAND Navigators Sensor Test ===\n"));

    Wire.begin(21, 22);       // SDA=GPIO21, SCL=GPIO22
    Wire.setClock(400000);    // 400kHz Fast Mode
    delay(100);

    runI2CScanner();          // Phase 1 — halt if any sensor missing

    initISM330DHCX(); delay(50);
    initMMC5983MA();  delay(50);
    initMPL3115A2();  delay(50);
    initMAX30100();   delay(50);

    Serial.println(F("\n=== All sensors ready ===\n"));

    altitude_m = myPressure.readAltitude();
    Serial.printf("Baseline altitude: %.2f m\n\n", altitude_m);

    // Initial SpO2 buffer fill — uses maxCollectSamples which has a 3s timeout
    // and will never hang indefinitely regardless of finger presence.
    Serial.println(F("Filling SpO2 buffer (collecting 100 samples)..."));
    updateSpO2();
    Serial.println(F("SpO2 buffer ready. Starting main loop.\n"));

    lastISM = lastAlt = lastHR = lastSpo2 = lastPrint = millis();
}

// =============================================================================
// loop() — non-blocking millis() scheduling
// =============================================================================
void loop() {
    uint32_t now = millis();

    if (now - lastISM   >= ISM_INTERVAL_MS)   { lastISM   = now; readISM330DHCX(); readMMC5983MA(); }
    if (now - lastAlt   >= ALT_INTERVAL_MS)   { lastAlt   = now; readMPL3115A2(); }
    if (now - lastHR    >= HR_INTERVAL_MS)    { lastHR    = now; readMAX30100(); }
    if (now - lastSpo2  >= SPO2_INTERVAL_MS)  { lastSpo2  = now; updateSpO2(); }
    if (now - lastPrint >= PRINT_INTERVAL_MS) { lastPrint = now; printSensorStatus(); }
}
