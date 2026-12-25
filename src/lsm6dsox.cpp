#include <Arduino.h>
#include <SPI.h>
#include <EEPROM.h>
#include <string.h>
#include "lsm6dsox.h"

// --------------------------------------------------------
// SPI SETTINGS — static instance, not recreated per-call.
// Matches the working standalone sketch exactly.
// --------------------------------------------------------
static SPISettings _spi_settings(LSM6DSOX_SPI_CLOCK, MSBFIRST, SPI_MODE3);

// --------------------------------------------------------
// PRIVATE — SPI HELPERS
// --------------------------------------------------------

// CS_SETTLE_NS — IMXRT1062 issues SPI clocks faster than the CS line
// physically settles at the sensor. Without this, the first bit of the
// register byte can be clocked while CS is still mid-transition, giving
// garbled reads that look like SPI mode/wiring problems.
// 125 ns matches bolderflight's invensense-imu reference driver.
#define CS_SETTLE_NS 125

static void write_register(uint8_t reg, uint8_t value) {
    SPI.beginTransaction(_spi_settings);
    digitalWriteFast(PIN_IMU_CS, LOW);
    delayNanoseconds(CS_SETTLE_NS);
    SPI.transfer(reg & 0x7F);   
    SPI.transfer(value);
    digitalWriteFast(PIN_IMU_CS, HIGH);
    delayNanoseconds(CS_SETTLE_NS);
    SPI.endTransaction();
}

static uint8_t read_register(uint8_t reg) {
    SPI.beginTransaction(_spi_settings);
    digitalWriteFast(PIN_IMU_CS, LOW);
    delayNanoseconds(CS_SETTLE_NS);
    SPI.transfer(reg | 0x80);   
    uint8_t value = SPI.transfer(0x00);
    digitalWriteFast(PIN_IMU_CS, HIGH);
    delayNanoseconds(CS_SETTLE_NS);
    SPI.endTransaction();
    return value;
}

/**
 * Burst-read `length` bytes starting at `reg`.
 * IF_INC=1 set in init so the sensor auto-increments the register address.
 */
static void read_registers(uint8_t reg, uint8_t length, uint8_t *buf) {
    SPI.beginTransaction(_spi_settings);
    digitalWriteFast(PIN_IMU_CS, LOW);
    delayNanoseconds(CS_SETTLE_NS);
    SPI.transfer(reg | 0x80);   // read flag
    // In-place block transfer: TX dummy bytes, RX directly into buf.
    // On Teensy 4.0 this uses the SPI peripheral's hardware transfer path
    // and is meaningfully faster than a per-byte loop at 833 Hz IMU rate.
    SPI.transfer(buf, length);
    digitalWriteFast(PIN_IMU_CS, HIGH);
    delayNanoseconds(CS_SETTLE_NS);
    SPI.endTransaction();
}

// --------------------------------------------------------
// PRIVATE — RAW CONVERSION
// --------------------------------------------------------

static inline int16_t to_int16(uint8_t low, uint8_t high) {
    return (int16_t)((uint16_t)(high << 8) | low);
}

// --------------------------------------------------------
// PUBLIC API
// --------------------------------------------------------

bool lsm6dsox_init() {
    // CS pin setup and SPI.begin() must be called in setup() BEFORE this
    // function — see main.cpp and the note in lsm6dsox.h

    // 1. Software reset — poll SW_RESET bit until it self-clears (typ <50 µs).
    // A 10 ms timeout is used; failure indicates the sensor is not responding.
    // Keep this reset even after the 4.7K CS pull-up (H1) is fitted — it also
    // covers brownouts where the sensor retains stale register state.
    write_register(LSM6DSOX_REG_CTRL3_C, LSM6DSOX_SW_RESET);
    {
        uint32_t t0 = millis();
        while (read_register(LSM6DSOX_REG_CTRL3_C) & LSM6DSOX_SW_RESET) {
            if (millis() - t0 > 10) return false;
        }
    }

    // 2. WHO_AM_I
    uint8_t chip_id = read_register(LSM6DSOX_REG_WHO_AM_I);
    Serial.print("    LSM6DSOX WHO_AM_I: 0x"); Serial.println(chip_id, HEX);
    if (chip_id != LSM6DSOX_CHIP_ID) return false;

    // 3. CTRL3_C: BDU (0x40) + IF_INC (0x04) = 0x44
    write_register(LSM6DSOX_REG_CTRL3_C, LSM6DSOX_CTRL3_INIT);

    // 4. Accel: 833 Hz, ±16 g
    write_register(LSM6DSOX_REG_CTRL1_XL, LSM6DSOX_XL_833HZ_16G);

    // 5. Gyro: 833 Hz, ±2000 dps
    write_register(LSM6DSOX_REG_CTRL2_G, LSM6DSOX_G_833HZ_2000DPS);

    // 6. Turn-on settling — the gyro's MEMS resonator and internal filter
    // need time to converge after being enabled. Measured on the bench:
    // the first sample after this write can show a transient of 100+ dps
    // on a stationary board, decaying to <1 dps within ~60 ms. Accel shows
    // no equivalent transient (no resonant drive, settles far faster), so
    // this is specific to the gyro path. Block here rather than making
    // every caller discard its first few reads.
    delay(100);

    return true;
}

void lsm6dsox_probe(uint8_t *who, uint8_t *ctrl1) {
    *who   = read_register(LSM6DSOX_REG_WHO_AM_I);
    *ctrl1 = read_register(LSM6DSOX_REG_CTRL1_XL);
}

// Consecutive-sample fault tracking — see LSM6DSOX_FROZEN_STREAK /
// LSM6DSOX_FAULT_STREAK in lsm6dsox.h for why this is streak-based rather
// than a single-sample check.
static uint8_t _prev_raw[12];
static bool    _have_prev_raw    = false;
static uint8_t _identical_streak = 0;
static uint8_t _bad_streak       = 0;

void lsm6dsox_read(LSM6DSOX_Data *out, const GyroBias *bias) {
    uint8_t data[12];
    read_registers(LSM6DSOX_REG_OUTX_L_G, 12, data);

    bool all_ff = true, all_00 = true;
    for (int i = 0; i < 12; i++) {
        if (data[i] != 0xFF) all_ff = false;
        if (data[i] != 0x00) all_00 = false;
    }

    if (_have_prev_raw && memcmp(data, _prev_raw, sizeof(data)) == 0) {
        if (_identical_streak < 0xFF) _identical_streak++;
    } else {
        _identical_streak = 0;
    }
    memcpy(_prev_raw, data, sizeof(data));
    _have_prev_raw = true;

    bool sample_bad = all_ff || all_00 || (_identical_streak >= LSM6DSOX_FROZEN_STREAK);
    if (sample_bad) {
        if (_bad_streak < 0xFF) _bad_streak++;
    } else {
        _bad_streak = 0;
    }

    out->gx = to_int16(data[0], data[1]) * LSM6DSOX_GYRO_SCALE;
    out->gy = to_int16(data[2], data[3]) * LSM6DSOX_GYRO_SCALE;
    out->gz = to_int16(data[4], data[5]) * LSM6DSOX_GYRO_SCALE;

    out->ax = to_int16(data[6],  data[7])  * LSM6DSOX_ACCEL_SCALE;
    out->ay = to_int16(data[8],  data[9])  * LSM6DSOX_ACCEL_SCALE;
    out->az = to_int16(data[10], data[11]) * LSM6DSOX_ACCEL_SCALE;

    if (bias) {
        out->gx -= bias->x;
        out->gy -= bias->y;
        out->gz -= bias->z;
    }

    out->valid = (_bad_streak < LSM6DSOX_FAULT_STREAK);
}

bool lsm6dsox_calibrate_gyro(GyroBias *bias, void (*keepalive)()) {
    Serial.println("  Calibrating gyro — keep still...");
    float sx = 0, sy = 0, sz = 0;

    for (int i = 0; i < GYRO_CALIB_SAMPLES; i++) {
        if (keepalive) keepalive();

        LSM6DSOX_Data d;
        lsm6dsox_read(&d, nullptr);
        if (!d.valid) return false;

        if (fabsf(d.gx) > GYRO_MOTION_THRESHOLD ||
            fabsf(d.gy) > GYRO_MOTION_THRESHOLD ||
            fabsf(d.gz) > GYRO_MOTION_THRESHOLD) {
            Serial.println("  Motion detected — calibration aborted");
            return false;
        }

        sx += d.gx;
        sy += d.gy;
        sz += d.gz;

        if (i % 200 == 0) {
            Serial.print("  ... sample "); Serial.print(i);
            Serial.print("/"); Serial.println(GYRO_CALIB_SAMPLES);
        }
        delay(2);
    }

    bias->x = sx / GYRO_CALIB_SAMPLES;
    bias->y = sy / GYRO_CALIB_SAMPLES;
    bias->z = sz / GYRO_CALIB_SAMPLES;

    Serial.print("  Bias: x="); Serial.print(bias->x, 4);
    Serial.print(" y="); Serial.print(bias->y, 4);
    Serial.print(" z="); Serial.println(bias->z, 4);

    return true;
}

void lsm6dsox_save_bias(const GyroBias *bias) {
    EEPROM.put(GYRO_BIAS_EEPROM_ADDR, (uint16_t)GYRO_BIAS_MAGIC);
    EEPROM.put(GYRO_BIAS_EEPROM_ADDR + sizeof(uint16_t), *bias);
}

bool lsm6dsox_load_bias(GyroBias *bias) {
    uint16_t magic;
    EEPROM.get(GYRO_BIAS_EEPROM_ADDR, magic);
    if (magic != GYRO_BIAS_MAGIC) {
        bias->x = bias->y = bias->z = 0.0f;
        return false;
    }
    EEPROM.get(GYRO_BIAS_EEPROM_ADDR + sizeof(uint16_t), *bias);
    return true;
}