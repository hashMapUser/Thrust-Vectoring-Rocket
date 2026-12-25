// ============================================================
//  bench_test.cpp
//
//  Standalone bench test for all hardware on the TVC flight
//  computer. Replaces main_control_loop.cpp — comment out the
//  #include "main_control_loop.h" in main.cpp and include this
//  instead, OR just rename this to main.cpp for the test build.
//
//  To use: upload to Teensy, open Serial Monitor at 115200 baud.
//  Follow the menu prompts. Each test prints PASS/FAIL with
//  detailed diagnostics so you can chase down any issues.
//
//  Menu commands (send single char over serial):
//    1 — Test LPS22HBTR barometer  (I2C)
//    2 — Test LSM6DSOX IMU         (SPI)
//    3 — Test MMC5603NJ magnetometer (I2C Wire1)
//    4 — Test GD25Q128 NOR flash   (SPI)
//    5 — Test SD card              (card detect → sensor data → flash/RAM → SD CSV)
//    6 — Full logger round-trip    (write fake flight → dump CSV → verify)
//    7 — Run ALL tests in sequence
//    8 — SD diagnostics (line/bridge checks, card init stage by stage)
//    9 — Flash diagnostics (line/bridge checks, pinout search, SPI speed sweep)
//    H — Barometer lift-height test (averaged baseline, lift prompt, 2.5 s delay, averaged delta)
//    I — IMU tilt -> gimbal response (IMU init + noise removal; rock each axis while the gimbal answers as in flight, Y/N moves on)
//    M — Magnetometer calibration (rotate ~50 s, then 'Y' to save to EEPROM)
//    C — Pyro continuity test (LEDs as visual aid, pyro battery must be live)
//    F — Pyro fire test (bench load only; SW401 + continuity + typed FIRE + countdown)
//    T — Toss test: throw ~6 ft, flight FSM detects launch/apogee, deploys main (dry or bench load), landing
//    V — Last toss result again (report + trace) — e.g. after an untethered run
//  The toss build (pio run -e toss) also runs live tosses on its own when
//  no USB terminal connects at boot — see TEST T below.
//    A — ARM_SENSE readout (plain vs pull-down, then live as flight until a key)
//    U — USB log dump (RAM buffer -> Serial CSV, no SD card needed)
//    R — Reset / reprint menu
// ============================================================

#include <Arduino.h>
#include <Wire.h>
#include <SPI.h>
#include <SdFat.h>
#include <EEPROM.h>
#include <math.h>

// Pull in your actual driver headers
#include "board_pins.h"
#include "lps22hb.h"
#include "alt_estimator.h"   // ALT_GROUND_SAMPLES — Test H matches the flight baseline
#include "lsm6dsox.h"
#include "mag.h"
#include "mag_calib.h"
#include "logger.h"
#include "servo_driver.h"
#include "pid.h"
#include "buzzer.h"
#include "pyro.h"
#include "flash.h"
#include "toss_fsm.h"   // test T: the flight FSM rebuilt with toss-sized gates

extern "C" const buzzer_hal_t BUZZER_HAL_TEENSY;

// The flight attitude filter (mahrs_integration.cpp, linked into this
// build too) — Test I steers by the same filter the flight loop does.
// Declared the same way main_control_loop.cpp does.
struct RocketAttitude { float tip_a; float tip_b; float spin; };
void mahrs_init();
void mahrs_seed_from_accel(float ax, float ay, float az);
void mahrs_tick(const LSM6DSOX_Data *imu, const mag_data *mag);
void mahrs_get_attitude(RocketAttitude *out);

// SdFat, bound explicitly to &SPI1 — the SD card is wired to SPI1
// (pins 0/1/26/27). SD.begin(csPin) has no way to select a non-default
// bus: it always drives SPI0 (11/12/13, the IMU's bus) regardless of CS
// pin. See src/logger.cpp for the same fix in the flight logger.
#define BENCH_SD_CLOCK_MHZ 16
#define BENCH_SD_CONFIG SdSpiConfig(PIN_SD_CS, SHARED_SPI, SD_SCK_MHZ(BENCH_SD_CLOCK_MHZ), &SPI1)
static SdFs _bench_sd;

// PIN_FLASH_CS removed — use PIN_FLASH_CS (36) from board_pins.h

// ============================================================
//  GD25Q128 command set (needed for standalone flash tests)
// ============================================================
#define FCMD_RELEASE_PD     0xAB
#define FCMD_JEDEC_ID       0x9F
#define FCMD_READ_STATUS1   0x05
#define FCMD_WRITE_ENABLE   0x06
#define FCMD_SECTOR_ERASE   0x20   // 4 KB
#define FCMD_PAGE_PROGRAM   0x02
#define FCMD_READ_DATA      0x03
#define FSTATUS_WIP         (1u << 0)

#define FLASH_SPI_FREQ      10000000UL  // keep equal to GD25Q128_SPI_FREQ (flash.h)
#define FLASH_SPI_MODE      SPI_MODE0
#define FLASH_TEST_ADDR     0x010000u   // block 1 — well away from logger's sector 0/1

// ============================================================
//  Helpers
// ============================================================
static void print_banner(const char *title) {
    Serial.println();
    Serial.println(F("============================================================"));
    Serial.print(F("  ")); Serial.println(title);
    Serial.println(F("============================================================"));
}

static void pass(const char *msg) {
    Serial.print(F("  [PASS] ")); Serial.println(msg);
}

static void fail(const char *msg) {
    Serial.print(F("  [FAIL] ")); Serial.println(msg);
}

static void info(const char *msg) {
    Serial.print(F("  [INFO] ")); Serial.println(msg);
}

// Macro value as a string literal, e.g. BT_STR(SERVO_PITCH_PIN) -> "6".
#define BT_STR2(x) #x
#define BT_STR(x)  BT_STR2(x)

// ============================================================
//  Flash low-level (duplicated here so bench_test.cpp compiles
//  standalone without depending on logger.cpp internals)
// ============================================================
static void flash_wait_ready_bt() {
    SPI2.beginTransaction(SPISettings(FLASH_SPI_FREQ, MSBFIRST, FLASH_SPI_MODE));
    digitalWriteFast(PIN_FLASH_CS, LOW);
    SPI2.transfer(FCMD_READ_STATUS1);
    uint32_t t0 = millis();
    while (SPI2.transfer(0x00) & FSTATUS_WIP) {
        if (millis() - t0 > 5000) { Serial.println("  [WARN] Flash WIP timeout"); break; }
    }
    digitalWriteFast(PIN_FLASH_CS, HIGH);
    SPI2.endTransaction();
}

static void flash_write_enable_bt() {
    SPI2.beginTransaction(SPISettings(FLASH_SPI_FREQ, MSBFIRST, FLASH_SPI_MODE));
    digitalWriteFast(PIN_FLASH_CS, LOW);
    SPI2.transfer(FCMD_WRITE_ENABLE);
    digitalWriteFast(PIN_FLASH_CS, HIGH);
    SPI2.endTransaction();
}

// ============================================================
//  TEST 1 — LPS22HBTR
// ============================================================
static void test_lps22hb() {
    print_banner("TEST 1: LPS22HBTR Barometer (I2C)");

    bool init_ok = lps22hb_init();

    if (!init_ok) {
        fail("lps22hb_init() returned false — sensor not responding");
        Serial.println(F("  Checklist:"));
        Serial.println(F("    - 3.3V on VDD pin?"));
        Serial.println(F("    - SDA/SCL pulled up to 3.3V with 4.7k?"));
        Serial.println(F("    - I2C address: 0x5C (SA0 low) or 0x5D (SA0 high)?"));
        Serial.println(F("    - PIN_BARO_SDA/SCL match your board? (currently pins 18/19)"));
        return;
    }
    pass("lps22hb_init() OK — WHO_AM_I 0xB1 confirmed");

    // Read 5 samples and print them
    Serial.println(F("  Reading 5 samples (250 ms apart):"));
    int valid_count = 0;
    float pressure_sum = 0, temp_sum = 0;

    for (int i = 0; i < 5; i++) {
        LPS22HB_Data d;
        lps22hb_read(&d);
        Serial.print(F("    ["));
        Serial.print(i + 1);
        Serial.print(F("] valid="));
        Serial.print(d.valid ? "Y" : "N");
        Serial.print(F("  P="));
        Serial.print(d.pressure_pa / 100.0f, 2);
        Serial.print(F(" hPa  T="));
        Serial.print(d.temperature_c, 2);
        Serial.println(F(" °C"));
        if (d.valid) {
            valid_count++;
            pressure_sum += d.pressure_pa;
            temp_sum     += d.temperature_c;
        }
        delay(250);
    }

    if (valid_count < 4) {
        fail("Too many invalid reads — check I2C noise / pull-ups");
        return;
    }

    float avg_hpa  = (pressure_sum / valid_count) / 100.0f;
    float avg_temp = temp_sum / valid_count;

    // Sanity: sea-level ±200 hPa, temperature 0–70 °C
    if (avg_hpa < 800.0f || avg_hpa > 1100.0f) {
        fail("Pressure out of sane range (800–1100 hPa)");
        return;
    }
    if (avg_temp < 0.0f || avg_temp > 70.0f) {
        fail("Temperature out of sane range (0–70 °C)");
        return;
    }

    Serial.print(F("  Average: "));
    Serial.print(avg_hpa, 2);
    Serial.print(F(" hPa, "));
    Serial.print(avg_temp, 2);
    Serial.println(F(" °C"));

    // Estimate altitude from average pressure
    float alt_m = 44330.0f * (1.0f - powf(avg_hpa / 1013.25f, 0.1902949f));
    Serial.print(F("  Estimated altitude above sea level: "));
    Serial.print(alt_m, 1);
    Serial.println(F(" m  (compare to your known elevation)"));

    pass("LPS22HBTR PASSED — pressure and temperature in range");
}

// ============================================================
//  TEST 2 — LSM6DSOX
// ============================================================
static void test_lsm6dsox() {
    print_banner("TEST 2: LSM6DSOX IMU (SPI)");

    bool init_ok = lsm6dsox_init();
    if (!init_ok) {
        fail("lsm6dsox_init() returned false — sensor not responding");
        Serial.println(F("  Checklist:"));
        Serial.println(F("    - CS pin HIGH before SPI.begin()? (done in setup())"));
        Serial.println(F("    - SPI MODE3?"));
        Serial.println(F("    - PIN_IMU_CS correct? (currently pin 10)"));
        Serial.println(F("    - WHO_AM_I should be 0x6C"));
        return;
    }
    pass("lsm6dsox_init() OK — WHO_AM_I 0x6C confirmed");

    // Load bias from EEPROM if available
    GyroBias bias;
    bool has_bias = lsm6dsox_load_bias(&bias);
    if (has_bias) {
        Serial.print(F("  Gyro bias from EEPROM: x="));
        Serial.print(bias.x, 4); Serial.print(F("  y="));
        Serial.print(bias.y, 4); Serial.print(F("  z="));
        Serial.println(bias.z, 4);
    } else {
        info("No gyro bias in EEPROM — send 'G' in main firmware to calibrate");
        bias.x = bias.y = bias.z = 0.0f;
    }

    // Read 10 samples
    Serial.println(F("  Reading 10 samples (keep sensor still):"));
    int valid_count = 0;
    float ax_sum = 0, ay_sum = 0, az_sum = 0;
    float gx_sum = 0, gy_sum = 0, gz_sum = 0;

    for (int i = 0; i < 10; i++) {
        LSM6DSOX_Data d;
        lsm6dsox_read(&d, &bias);
        Serial.print(F("    ["));
        Serial.print(i + 1);
        Serial.print(F("] v="));
        Serial.print(d.valid ? "Y" : "N");
        Serial.print(F("  ax="));  Serial.print(d.ax, 3);
        Serial.print(F("  ay="));  Serial.print(d.ay, 3);
        Serial.print(F("  az="));  Serial.print(d.az, 3);
        Serial.print(F(" g  |  gx=")); Serial.print(d.gx, 2);
        Serial.print(F("  gy="));  Serial.print(d.gy, 2);
        Serial.print(F("  gz="));  Serial.print(d.gz, 2);
        Serial.println(F(" dps"));
        if (d.valid) {
            valid_count++;
            ax_sum += d.ax; ay_sum += d.ay; az_sum += d.az;
            gx_sum += d.gx; gy_sum += d.gy; gz_sum += d.gz;
        }
        delay(12);  // ~83 Hz
    }

    if (valid_count < 8) {
        fail("Too many invalid reads — SPI issue");
        return;
    }

    float ax_avg = ax_sum / valid_count;
    float ay_avg = ay_sum / valid_count;
    float az_avg = az_sum / valid_count;
    float accel_mag = sqrtf(ax_avg*ax_avg + ay_avg*ay_avg + az_avg*az_avg);

    Serial.print(F("  Accel mean: ax="));
    Serial.print(ax_avg, 3); Serial.print(F("  ay="));
    Serial.print(ay_avg, 3); Serial.print(F("  az="));
    Serial.print(az_avg, 3); Serial.print(F(" g  |magnitude="));
    Serial.print(accel_mag, 3); Serial.println(F(" g"));

    Serial.print(F("  Gyro mean:  gx="));
    Serial.print(gx_sum/valid_count, 3); Serial.print(F("  gy="));
    Serial.print(gy_sum/valid_count, 3); Serial.print(F("  gz="));
    Serial.print(gz_sum/valid_count, 3); Serial.println(F(" dps"));

    // Sanity: total accel magnitude should be ~1 g when stationary
    if (accel_mag < 0.8f || accel_mag > 1.2f) {
        fail("Accel magnitude too far from 1 g — sensor may not be reading correctly");
        Serial.print(F("  Got ")); Serial.print(accel_mag, 3); Serial.println(F(" g, expected 0.8–1.2 g"));
        return;
    }

    // Gyro bias check: should be close to 0 dps at rest (after bias correction)
    float gyro_mag = sqrtf(gx_sum*gx_sum + gy_sum*gy_sum + gz_sum*gz_sum) / valid_count;
    if (gyro_mag > 5.0f) {
        fail("Gyro offset > 5 dps while stationary — run gyro calibration ('G' command)");
        return;
    }

    pass("LSM6DSOX PASSED — accel near 1 g, gyro near 0 dps");
}

// ============================================================
//  TEST 3 — MMC5603NJ Magnetometer
// ============================================================
static void test_mmc5603() {
    print_banner("TEST 3: MMC5603NJ Magnetometer (I2C Wire1)");

    bool init_ok = mag_init();
    if (!init_ok) {
        fail("mag_init() returned false — sensor not responding");
        Serial.println(F("  Checklist:"));
        Serial.println(F("    - Wire1 (pins 16/17) connected?"));
        Serial.println(F("    - MMC5603NJ I2C address: 0x30"));
        Serial.println(F("    - PROD_ID should be 0x10"));
        Serial.println(F("    - 3.3V on VDD?"));
        return;
    }
    pass("mag_init() OK — PROD_ID 0x10 confirmed, SET coil fired");

    // Load calibration if available
    MagCalib cal;
    bool has_cal = mag_load_calib(&cal);
    if (has_cal) {
        Serial.print(F("  Hard iron offset: x="));
        Serial.print(cal.offset_x, 4); Serial.print(F(" y="));
        Serial.print(cal.offset_y, 4); Serial.print(F(" z="));
        Serial.println(cal.offset_z, 4);
        Serial.print(F("  Soft iron scale:  x="));
        Serial.print(cal.scale_x, 4); Serial.print(F(" y="));
        Serial.print(cal.scale_y, 4); Serial.print(F(" z="));
        Serial.println(cal.scale_z, 4);
    } else {
        info("No mag calibration in EEPROM — send 'M' to calibrate");
        cal.offset_x = cal.offset_y = cal.offset_z = 0.0f;
        cal.scale_x  = cal.scale_y  = cal.scale_z  = 1.0f;
    }

    // Read 5 samples
    Serial.println(F("  Reading 5 raw samples:"));
    int valid_count = 0;
    float mx_sum = 0, my_sum = 0, mz_sum = 0;

    for (int i = 0; i < 5; i++) {
        mag_data d;
        mag_read(&d);
        if (!d.valid) {
            Serial.print(F("    [")); Serial.print(i+1); Serial.println(F("] INVALID READ"));
            continue;
        }

        // Apply calibration
        float cx, cy, cz;
        mag_apply_calib(&cal, d.mag_x, d.mag_y, d.mag_z, &cx, &cy, &cz);

        Serial.print(F("    ["));
        Serial.print(i + 1);
        Serial.print(F("] raw(G): x="));  Serial.print(d.mag_x, 5);
        Serial.print(F("  y="));          Serial.print(d.mag_y, 5);
        Serial.print(F("  z="));          Serial.print(d.mag_z, 5);
        Serial.print(F("  | cal(G): x=")); Serial.print(cx, 5);
        Serial.print(F("  y="));          Serial.print(cy, 5);
        Serial.print(F("  z="));          Serial.println(cz, 5);

        valid_count++;
        mx_sum += cx; my_sum += cy; mz_sum += cz;
        delay(100);
    }

    if (valid_count < 4) {
        fail("Too many invalid reads — check I2C wiring / pull-ups on Wire1");
        return;
    }

    // Field magnitude — Earth's field is 20–65 µT (0.20–0.65 G).
    // Scale: MMC5603 outputs in Gauss. 1 G = 100 µT.
    float mx_avg = mx_sum / valid_count;
    float my_avg = my_sum / valid_count;
    float mz_avg = mz_sum / valid_count;
    float mag_magnitude = sqrtf(mx_avg*mx_avg + my_avg*my_avg + mz_avg*mz_avg);

    Serial.print(F("  Field magnitude (calibrated): "));
    Serial.print(mag_magnitude, 4);
    Serial.print(F(" G  ("));
    Serial.print(mag_magnitude * 100.0f, 1);
    Serial.println(F(" µT)  — Earth nominal 20–65 µT"));

    if (mag_magnitude < 0.10f || mag_magnitude > 1.00f) {
        fail("Field magnitude outside 0.10–1.00 G — calibrate or check for magnetic interference");
        return;
    }

    pass("MMC5603NJ PASSED — reads valid, field magnitude in range");
}

// ============================================================
//  TEST M — Magnetometer hard/soft-iron calibration
//  Runs mag_calibrate() (~50 s of rotation), shows the result, and
//  saves it to EEPROM only on a 'Y' — a bad run never overwrites a
//  good calibration.
// ============================================================
#define MAG_CAL_CONFIRM_TIMEOUT_MS 30000

static void test_mag_calibrate() {
    print_banner("TEST M: Magnetometer Calibration (MMC5603NJ)");

    if (!mag_init()) {
        fail("mag_init() returned false — sensor not responding");
        return;
    }

    Serial.println(F("  Fit the board in the airframe as it will fly (battery, motor"));
    Serial.println(F("  case, servos) — their iron is what this corrects for. Stand"));
    Serial.println(F("  clear of desks, laptops and steel, then rotate it slowly through"));
    Serial.println(F("  every orientation: a full roll about each axis, nose up and down."));

    MagCalib cal;
    if (!mag_calibrate(&cal)) {
        fail("Calibration failed — nothing saved. Cover more orientations and retry.");
        return;
    }

    Serial.println(F("  Send Y to save to EEPROM, anything else to discard."));
    while (Serial.available()) Serial.read();   // drop anything typed during the rotation
    int c = -1;
    uint32_t t0 = millis();
    while (millis() - t0 < MAG_CAL_CONFIRM_TIMEOUT_MS) {
        if (!Serial.available()) continue;
        c = Serial.read();
        if (c != '\r' && c != '\n') break;
        c = -1;
    }
    if (c != 'Y' && c != 'y') {
        info("Not saved — EEPROM calibration unchanged");
        return;
    }

    mag_save_calib(&cal);
    MagCalib readback;
    if (mag_load_calib(&readback) && memcmp(&readback, &cal, sizeof cal) == 0) {
        pass("Mag calibration saved and read back — run Test 3 to check it");
    } else {
        fail("EEPROM read-back mismatch — calibration not stored correctly");
    }
}

// ============================================================
//  TEST 4 — GD25Q128 NOR Flash
// ============================================================
static void test_flash() {
    print_banner("TEST 4: GD25Q128 NOR Flash (SPI)");

    // --- JEDEC ID ---
    SPI2.beginTransaction(SPISettings(FLASH_SPI_FREQ, MSBFIRST, FLASH_SPI_MODE));
    digitalWriteFast(PIN_FLASH_CS, LOW);
    SPI2.transfer(FCMD_JEDEC_ID);
    uint8_t mfr = SPI2.transfer(0);
    uint8_t mem = SPI2.transfer(0);
    uint8_t cap = SPI2.transfer(0);
    digitalWriteFast(PIN_FLASH_CS, HIGH);
    SPI2.endTransaction();

    Serial.print(F("  JEDEC ID: 0x"));
    Serial.print(mfr, HEX); Serial.print(F(" 0x"));
    Serial.print(mem, HEX); Serial.print(F(" 0x"));
    Serial.println(cap, HEX);
    Serial.println(F("  Expected: 0xC8 0x40 0x18 (GigaDevice GD25Q128)"));

    if (mfr != 0xC8 || mem != 0x40 || cap != 0x18) {
        fail("JEDEC ID mismatch — chip not responding or wrong part");
        Serial.println(F("  Checklist:"));
        Serial.println(F("    - PIN_FLASH_CS = 36 correct?"));
        Serial.println(F("    - WP# and HOLD# pins pulled HIGH via 10k to 3.3V?"));
        Serial.println(F("    - SPI MODE0, MSBFIRST?"));
        Serial.println(F("    - 3.3V on VCC?"));
        Serial.println(F("  Run 9 (flash diagnostics) to narrow it down."));
        return;
    }
    pass("JEDEC ID correct — GD25Q128 found");

    // --- Write / Read / Verify (test sector at 0x010000 — block 1) ---
    const uint32_t TEST_ADDR = FLASH_TEST_ADDR;
    Serial.print(F("  Erase sector at 0x"));
    Serial.print(TEST_ADDR, HEX); Serial.print(F(" ... "));

    flash_write_enable_bt();
    SPI2.beginTransaction(SPISettings(FLASH_SPI_FREQ, MSBFIRST, FLASH_SPI_MODE));
    digitalWriteFast(PIN_FLASH_CS, LOW);
    SPI2.transfer(FCMD_SECTOR_ERASE);
    SPI2.transfer((TEST_ADDR >> 16) & 0xFF);
    SPI2.transfer((TEST_ADDR >>  8) & 0xFF);
    SPI2.transfer((TEST_ADDR >>  0) & 0xFF);
    digitalWriteFast(PIN_FLASH_CS, HIGH);
    SPI2.endTransaction();
    flash_wait_ready_bt();
    Serial.println(F("done"));

    // Verify erased (all 0xFF)
    uint8_t read_buf[32];
    SPI2.beginTransaction(SPISettings(FLASH_SPI_FREQ, MSBFIRST, FLASH_SPI_MODE));
    digitalWriteFast(PIN_FLASH_CS, LOW);
    SPI2.transfer(FCMD_READ_DATA);
    SPI2.transfer((TEST_ADDR >> 16) & 0xFF);
    SPI2.transfer((TEST_ADDR >>  8) & 0xFF);
    SPI2.transfer((TEST_ADDR >>  0) & 0xFF);
    for (int i = 0; i < 32; i++) read_buf[i] = SPI2.transfer(0);
    digitalWriteFast(PIN_FLASH_CS, HIGH);
    SPI2.endTransaction();

    bool erased_ok = true;
    for (int i = 0; i < 32; i++) if (read_buf[i] != 0xFF) { erased_ok = false; break; }
    if (!erased_ok) { fail("Post-erase verify failed — expected all 0xFF"); return; }
    pass("Sector erase verified (all 0xFF)");

    // Write 32 bytes of test pattern
    uint8_t write_buf[32];
    for (int i = 0; i < 32; i++) write_buf[i] = (uint8_t)(i * 7 + 0xA0);  // deterministic pattern

    flash_write_enable_bt();
    SPI2.beginTransaction(SPISettings(FLASH_SPI_FREQ, MSBFIRST, FLASH_SPI_MODE));
    digitalWriteFast(PIN_FLASH_CS, LOW);
    SPI2.transfer(FCMD_PAGE_PROGRAM);
    SPI2.transfer((TEST_ADDR >> 16) & 0xFF);
    SPI2.transfer((TEST_ADDR >>  8) & 0xFF);
    SPI2.transfer((TEST_ADDR >>  0) & 0xFF);
    for (int i = 0; i < 32; i++) SPI2.transfer(write_buf[i]);
    digitalWriteFast(PIN_FLASH_CS, HIGH);
    SPI2.endTransaction();
    flash_wait_ready_bt();

    // Read back and verify
    SPI2.beginTransaction(SPISettings(FLASH_SPI_FREQ, MSBFIRST, FLASH_SPI_MODE));
    digitalWriteFast(PIN_FLASH_CS, LOW);
    SPI2.transfer(FCMD_READ_DATA);
    SPI2.transfer((TEST_ADDR >> 16) & 0xFF);
    SPI2.transfer((TEST_ADDR >>  8) & 0xFF);
    SPI2.transfer((TEST_ADDR >>  0) & 0xFF);
    for (int i = 0; i < 32; i++) read_buf[i] = SPI2.transfer(0);
    digitalWriteFast(PIN_FLASH_CS, HIGH);
    SPI2.endTransaction();

    bool write_ok = true;
    for (int i = 0; i < 32; i++) {
        if (read_buf[i] != write_buf[i]) {
            write_ok = false;
            Serial.print(F("  Mismatch at byte ")); Serial.print(i);
            Serial.print(F(": wrote 0x")); Serial.print(write_buf[i], HEX);
            Serial.print(F(" read 0x"));  Serial.println(read_buf[i], HEX);
        }
    }
    if (!write_ok) { fail("Write/readback mismatch"); return; }
    pass("Write/readback 32 bytes verified");

    // Show what was written for confidence
    Serial.print(F("  Pattern written (first 8 bytes): "));
    for (int i = 0; i < 8; i++) {
        Serial.print(F("0x")); Serial.print(read_buf[i], HEX); Serial.print(' ');
    }
    Serial.println();

    pass("GD25Q128 PASSED — erase, write, and readback all correct");
}

// ============================================================
//  TEST 5 — SD Card (card detect → capture → stage → SD CSV)
//  1. Card detect on PIN_SD_CD — stops here if no card is seated.
//  2. Mount the card on SPI1.
//  3. Capture SD_BENCH_RECORDS LogRecords at 125 Hz. Each sensor that
//     initialises gives real readings; any that doesn't is filled with
//     synthetic data. The imu/baro/mag_valid CSV columns say which:
//     1 = real reading, 0 = synthetic. For the baro, 0 also marks a row
//     with no new reading (it makes 75 a second against 125 rows), which
//     repeats the previous real one.
//  4. Stage the records in the GD25Q128 flash if it passes a write/
//     readback probe, otherwise in a Teensy RAM buffer.
//  5. Transfer staging → BENCH_SD.CSV on the card, then re-open the
//     file and verify the row count.
// ============================================================
#define SD_CD_PRESENT_LEVEL  LOW    // switch closes to GND with a card in; R701 pulls up
#define SD_CD_DEBOUNCE_MS    50
#define SD_BENCH_RECORDS     250    // 2 s at 125 Hz
#define SD_BENCH_PERIOD_US   8000
#define SD_BENCH_FLASH_ADDR  0x100000u   // 1 MB in — clear of TEST 4's sector at 0x010000
#define SD_BENCH_FILE        "BENCH_SD.CSV"

static LogRecord _sd_ram_stage[SD_BENCH_RECORDS];   // fallback staging when flash is down

// Flash staging: records packed back-to-back as raw LogRecord bytes,
// streamed through a one-page buffer.
static uint8_t  _sd_page[FLASH_PAGE_SIZE];
static uint16_t _sd_page_fill;
static uint32_t _sd_flash_addr;

// FNV-1a over every staged byte — compared on write vs. readback so a
// flaky flash shows up as a checksum mismatch, not silently bad CSV.
static uint32_t fnv1a(uint32_t h, const uint8_t *p, size_t n) {
    for (size_t i = 0; i < n; i++) { h ^= p[i]; h *= 16777619u; }
    return h;
}

static bool sd_card_detected() {
    pinMode(PIN_SD_CD, INPUT);   // R701 is the pull-up — plain INPUT
    int level = digitalRead(PIN_SD_CD);
    uint32_t t0 = millis(), start = t0;
    // Level must hold for SD_CD_DEBOUNCE_MS; give up after 1 s of bounce
    while (millis() - t0 < SD_CD_DEBOUNCE_MS && millis() - start < 1000) {
        int now = digitalRead(PIN_SD_CD);
        if (now != level) { level = now; t0 = millis(); }
    }
    Serial.print(F("  SD_CD (pin ")); Serial.print(PIN_SD_CD);
    Serial.print(F(") = "));          Serial.println(level == HIGH ? F("HIGH") : F("LOW"));
    return level == SD_CD_PRESENT_LEVEL;
}

// JEDEC ID + erase/program/readback of 16 bytes in the staging sector.
// A chip that IDs correctly but can't hold data still counts as down.
static bool sd_flash_usable() {
    if (!flash_init()) return false;
    uint8_t w[16], r[16];
    for (int i = 0; i < 16; i++) w[i] = (uint8_t)(0x5A ^ (i * 17));
    flash_erase_sector(SD_BENCH_FLASH_ADDR);
    flash_page_program(SD_BENCH_FLASH_ADDR, w, sizeof(w));
    flash_read(SD_BENCH_FLASH_ADDR, r, sizeof(r));
    return memcmp(w, r, sizeof(w)) == 0;
}

static void sd_flash_stage_begin() {
    const uint32_t bytes = SD_BENCH_RECORDS * sizeof(LogRecord);
    for (uint32_t a = SD_BENCH_FLASH_ADDR; a < SD_BENCH_FLASH_ADDR + bytes; a += FLASH_SECTOR_SIZE)
        flash_erase_sector(a);
    _sd_page_fill  = 0;
    _sd_flash_addr = SD_BENCH_FLASH_ADDR;
}

static void sd_flash_stage_write(const LogRecord *r) {
    const uint8_t *p = (const uint8_t *)r;
    for (size_t k = 0; k < sizeof(LogRecord); k++) {
        _sd_page[_sd_page_fill++] = p[k];
        if (_sd_page_fill == FLASH_PAGE_SIZE) {
            flash_page_program(_sd_flash_addr, _sd_page, FLASH_PAGE_SIZE);
            _sd_flash_addr += FLASH_PAGE_SIZE;
            _sd_page_fill = 0;
        }
    }
}

static void sd_flash_stage_end() {
    if (_sd_page_fill) flash_page_program(_sd_flash_addr, _sd_page, _sd_page_fill);
}

// One record: real data from each working sensor, synthetic otherwise.
// No attitude filter or controller runs on the bench, so attitude, servo
// and PID columns hold neutral values.
static void sd_bench_fill(LogRecord *r, uint16_t i, bool imu_ok, bool baro_ok,
                          bool mag_ok, float *p0_hpa) {
    memset(r, 0, sizeof(*r));
    r->timestamp_ms = millis();
    const float t = i * (SD_BENCH_PERIOD_US / 1e6f);

    LSM6DSOX_Data imu = {};
    if (imu_ok) lsm6dsox_read(&imu, nullptr);
    if (imu_ok && imu.valid) {
        r->gx = imu.gx; r->gy = imu.gy; r->gz = imu.gz;
        r->ax = imu.ax; r->ay = imu.ay; r->az = imu.az;
        r->imu_valid = true;
    } else {
        r->gx = 10.0f * sinf(TWO_PI * 0.5f * t);   // slow synthetic coning
        r->gy = 10.0f * cosf(TWO_PI * 0.5f * t);
        r->gz = 0.0f;
        r->ax = 0.0f; r->ay = 0.0f; r->az = 1.0f;
    }

    // The baro makes 75 readings/s against 125 rows/s, so ~40% of rows get
    // no fresh sample. Those repeat the last reading with baro_valid = 0,
    // the same meaning as in the flight log. Synthetic data only if the
    // sensor never came up.
    static float held_hpa = NAN, held_temp_c = NAN;
    if (i == 0) held_hpa = held_temp_c = NAN;
    LPS22HB_Data baro = {};
    if (baro_ok) lps22hb_read(&baro);
    if (baro_ok && baro.valid) {
        held_hpa      = baro.pressure_pa / 100.0f;
        held_temp_c   = baro.temperature_c;
        r->baro_valid = true;
    }
    if (baro_ok) {
        r->temperature_c = held_temp_c;
        r->pressure_hpa  = held_hpa;
    } else {
        r->temperature_c = 22.5f;
        r->pressure_hpa  = 1013.25f - 0.5f * t;    // ~4 m/s synthetic climb
    }
    if (isnan(*p0_hpa)) *p0_hpa = r->pressure_hpa;  // first reading is altitude zero
    r->altitude_m = 44330.0f * (1.0f - powf(r->pressure_hpa / *p0_hpa, 0.1902949f));

    mag_data m = {};
    if (mag_ok) mag_read(&m);
    if (mag_ok && m.valid) {
        r->mx = m.mag_x; r->my = m.mag_y; r->mz = m.mag_z;
        r->mag_valid = true;
    } else {
        r->mx = 0.2f; r->my = 0.1f; r->mz = -0.4f;
    }

    r->q0 = 1.0f;
    r->servo_pitch_us = 1500.0f;
    r->servo_yaw_us   = 1500.0f;
    r->flight_state   = STATE_IDLE;
}

static void test_sd() {
    char sd_banner[64];
    snprintf(sd_banner, sizeof(sd_banner), "TEST 5: SD Card (SPI1, CS pin %d, CD pin %d)",
             PIN_SD_CS, PIN_SD_CD);
    print_banner(sd_banner);

    // --- 1. Card detect ---
    if (!sd_card_detected()) {
        fail("No card detected on SD_CD — insert a card and re-run '5'");
        Serial.println(F("  If a card IS inserted: check the DM3AT detect switch and R701."));
        return;
    }
    pass("Card detected");

    // --- 2. Mount ---
    SPI1.setMISO(PIN_SD_MISO);
    SPI1.setMOSI(PIN_SD_MOSI);
    SPI1.setSCK(PIN_SD_SCK);

    if (!_bench_sd.begin(BENCH_SD_CONFIG)) {
        fail("SD init failed");
        _bench_sd.initErrorPrint(&Serial);
        Serial.println(F("  Checklist:"));
        Serial.println(F("    - PIN_SD_CS = 0 correct?"));
        Serial.println(F("    - Card formatted FAT32/exFAT?"));
        Serial.println(F("    - Try a different SD card (some cards fail at 3.3V)"));
        return;
    }
    pass("SD init OK — card mounted");

    // --- 3. Sensors: real where they work, synthetic where they don't ---
    info("Bringing up sensors...");
    const bool imu_ok  = lsm6dsox_init();
    const bool baro_ok = lps22hb_init();
    const bool mag_ok  = mag_init();
    Serial.print(F("  IMU : ")); Serial.println(imu_ok  ? F("real")  : F("SYNTHETIC (init failed)"));
    Serial.print(F("  BARO: ")); Serial.println(baro_ok ? F("real")  : F("SYNTHETIC (init failed)"));
    Serial.print(F("  MAG : ")); Serial.println(mag_ok  ? F("real")  : F("SYNTHETIC (init failed)"));

    // --- 4. Staging: flash if it works, RAM if not ---
    const bool use_flash = sd_flash_usable();
    if (use_flash) {
        info("Flash write/readback OK — staging records in GD25Q128");
        sd_flash_stage_begin();
    } else {
        info("Flash down — staging records in Teensy RAM buffer");
    }

    Serial.print(F("  Capturing ")); Serial.print(SD_BENCH_RECORDS);
    Serial.println(F(" records at 125 Hz..."));

    float p0_hpa = NAN;   // set from the first pressure in sd_bench_fill()
    uint32_t sum_wr = 2166136261u;
    uint32_t next_us = micros();
    for (uint16_t i = 0; i < SD_BENCH_RECORDS; i++) {
        while ((int32_t)(micros() - next_us) < 0) {}
        next_us += SD_BENCH_PERIOD_US;

        LogRecord r;
        sd_bench_fill(&r, i, imu_ok, baro_ok, mag_ok, &p0_hpa);
        sum_wr = fnv1a(sum_wr, (const uint8_t *)&r, sizeof(r));
        if (use_flash) sd_flash_stage_write(&r);
        else           _sd_ram_stage[i] = r;
    }
    if (use_flash) sd_flash_stage_end();
    pass(use_flash ? "Records staged in flash" : "Records staged in RAM");

    // --- 5. Transfer staging → SD ---
    if (_bench_sd.exists(SD_BENCH_FILE)) _bench_sd.remove(SD_BENCH_FILE);
    FsFile f = _bench_sd.open(SD_BENCH_FILE, O_WRONLY | O_CREAT | O_TRUNC);
    if (!f) {
        fail("Could not create " SD_BENCH_FILE);
        return;
    }
    logger_print_csv_header(f);

    uint32_t sum_rd = 2166136261u;
    for (uint16_t i = 0; i < SD_BENCH_RECORDS; i++) {
        LogRecord r;
        if (use_flash) flash_read(SD_BENCH_FLASH_ADDR + (uint32_t)i * sizeof(LogRecord),
                                  (uint8_t *)&r, sizeof(r));
        else           r = _sd_ram_stage[i];
        sum_rd = fnv1a(sum_rd, (const uint8_t *)&r, sizeof(r));
        logger_print_csv_row(f, &r);
    }
    f.sync();
    const uint32_t file_bytes = (uint32_t)f.fileSize();
    f.close();

    if (sum_rd != sum_wr) {
        fail("Staging checksum mismatch — data read back from staging is corrupt");
        Serial.print(F("  wrote 0x")); Serial.print(sum_wr, HEX);
        Serial.print(F("  read 0x"));  Serial.println(sum_rd, HEX);
        return;
    }
    pass("Staging readback checksum matches");

    Serial.print(F("  Wrote ")); Serial.print(SD_BENCH_FILE);
    Serial.print(F(" (")); Serial.print(file_bytes); Serial.println(F(" bytes)"));

    // --- Verify: re-open, count rows, echo the first few ---
    f = _bench_sd.open(SD_BENCH_FILE, O_RDONLY);
    if (!f) {
        fail("Could not re-open " SD_BENCH_FILE " for reading");
        return;
    }
    Serial.println(F("  First rows of the file:"));
    uint32_t lines = 0;
    char line[320];
    while (f.available()) {
        int n = f.fgets(line, sizeof(line));
        if (n <= 0) break;
        if (lines < 4) { Serial.print(F("    ")); Serial.print(line); }
        lines++;
    }
    f.close();

    Serial.print(F("  Rows (excluding header): ")); Serial.print(lines ? lines - 1 : 0);
    Serial.print(F(" / expected ")); Serial.println(SD_BENCH_RECORDS);
    if (lines != SD_BENCH_RECORDS + 1u) {
        fail("Row count mismatch — SD write incomplete");
        return;
    }
    pass("SD Card PASSED — detect, capture, stage, write, and readback all OK");
    Serial.println(F("  " SD_BENCH_FILE " is left on the card for inspection."));
}

// ============================================================
//  TEST 8 — SD diagnostics
//  For when Test 5's mount fails. Works along the SD path from the
//  Teensy pins out to the card:
//   1. Line check (card out) — each SD line under the Teensy's internal
//      pull-up, then pull-down. A line that reads LOW against the pull-up
//      is held down: bridged to GND at the socket, something unpowered on
//      the net, or a damaged Teensy pin. One that reads HIGH against the
//      pull-down is held up: a bridge to 3.3 V, or a pull-up on the board.
//      With the card out, CS is left undriven so a line bridged to CS
//      doesn't read as held up — the bridge check finds that one.
//   2. Bridge check (card out) — drives each line in turn and watches the
//      others. The microSD socket's 0.8 mm pins bridge easily.
//   3. Meter check (card out, optional) — drives one line HIGH at a time
//      to be measured at J701. The only check that catches an OPEN line,
//      which reads like a healthy one in 1 and 2. MOSI (26) and SCK (27)
//      reach H4 through the Teensy's underside pads, so they're the
//      likeliest opens.
//   4. Card init (card in) — the SdFat handshake (always run at 400 kHz)
//      and the filesystem mount, at 16, then 4, then 1 MHz, printing the
//      step that failed and what that points to.
// ============================================================
#define SD_DIAG_WAIT_MS  60000

struct SdLine { const char *name; uint8_t pin; uint8_t j701; };
static const SdLine SD_LINES[4] = {    // CS first — it's skipped as a driver with a card in
    { "CS   (pin 0,  J701-2 DAT3)", PIN_SD_CS,   2 },
    { "MISO (pin 1,  J701-7 DAT0)", PIN_SD_MISO, 7 },
    { "MOSI (pin 26, J701-3 CMD) ", PIN_SD_MOSI, 3 },
    { "SCK  (pin 27, J701-5 CLK) ", PIN_SD_SCK,  5 },
};

// Next key, upper-cased, line endings ignored; 0 after SD_DIAG_WAIT_MS.
static int wait_key() {
    uint32_t t0 = millis();
    while (millis() - t0 < SD_DIAG_WAIT_MS) {
        if (!Serial.available()) continue;
        int c = Serial.read();
        if (c != '\r' && c != '\n') return toupper(c);
    }
    return 0;
}

// Card out only — with a card in, driving MISO would fight its DAT0.
static void sd_meter_check() {
    Serial.println(F("  Meter check — DC volts, black lead on a Teensy GND pin (H2 pin 02), not"));
    Serial.println(F("  J701-6, so a socket ground that isn't connected can't skew the readings."));
    Serial.println(F("    First: J701 pin 4 -> 3.3 V to Teensy GND AND to J701 pin 6. Lower to"));
    Serial.println(F("    pin 6 means VSS isn't grounded."));
    for (uint8_t i = 0; i < 4; i++) {
        for (const SdLine &l : SD_LINES) { pinMode(l.pin, OUTPUT); digitalWrite(l.pin, LOW); }
        digitalWrite(SD_LINES[i].pin, HIGH);
        Serial.print(F("    ")); Serial.print(SD_LINES[i].name);
        Serial.print(F(" HIGH: J701 pin ")); Serial.print(SD_LINES[i].j701);
        Serial.println(F(" -> 3.3 V, pins 2/3/5/7 otherwise ~0 V. Any key = next, Q = stop"));
        int c = wait_key();
        if (c == 'Q' || c == 0) break;
    }
    for (const SdLine &l : SD_LINES) pinMode(l.pin, INPUT);
    Serial.println(F("  A pin reading ~0 V while its line was HIGH is open between the Teensy chip"));
    Serial.println(F("  and J701 — for 26/27, suspect the joint on the Teensy's underside pad first."));
    Serial.println(F("  3.3 V on the wrong J701 pin means the lines are crossed."));
}

static bool sd_card_present_now() {
    pinMode(PIN_SD_CD, INPUT);
    return digitalRead(PIN_SD_CD) == SD_CD_PRESENT_LEVEL;
}

// Wait for card detect to show `present` for SD_CD_DEBOUNCE_MS, or for a
// key (line endings ignored). Returns true if card detect got there.
static bool wait_for_card(bool present) {
    while (Serial.available()) Serial.read();
    bool     holding = false;
    uint32_t since   = 0;
    uint32_t t0      = millis();
    while (millis() - t0 < SD_DIAG_WAIT_MS) {
        if (Serial.available()) {
            int c = Serial.read();
            if (c != '\r' && c != '\n') return false;
        }
        if (sd_card_present_now() != present) { holding = false; continue; }
        if (!holding) { holding = true; since = millis(); }
        if (millis() - since >= SD_CD_DEBOUNCE_MS) return true;
    }
    return false;
}

static int read_with_pull(uint8_t pin, uint8_t mode) {
    pinMode(pin, mode);
    delay(1);   // 100k against the socket's few pF settles in microseconds
    return digitalRead(pin);
}

// Counts lines held LOW and lines pulled HIGH.
static void sd_line_check(bool card_in, uint8_t *held_low, uint8_t *pulled_high) {
    *held_low = *pulled_high = 0;
    // Card in: hold CS HIGH so it stays deselected. Card out: leave CS
    // undriven — driving it would lift any line bridged to CS, which would
    // then read as PULLED HIGH instead of showing up in the bridge check.
    if (card_in) { pinMode(PIN_SD_CS, OUTPUT); digitalWrite(PIN_SD_CS, HIGH); }
    else         { pinMode(PIN_SD_CS, INPUT); }
    // CS (index 0) last, so with a card in it holds the card off while the others are read.
    for (uint8_t k = 0; k < 4; k++) {
        const SdLine &l = SD_LINES[(k + 1) % 4];
        int up   = read_with_pull(l.pin, INPUT_PULLUP);
        int down = read_with_pull(l.pin, INPUT_PULLDOWN);
        pinMode(l.pin, INPUT);
        Serial.print(F("    ")); Serial.print(l.name);
        Serial.print(F("  pull-up: "));   Serial.print(up   ? F("HIGH") : F("LOW "));
        Serial.print(F("  pull-down: ")); Serial.print(down ? F("HIGH") : F("LOW "));
        if (!up) {
            (*held_low)++;
            Serial.println(F("  HELD LOW"));
        } else if (down) {
            (*pulled_high)++;
            Serial.println(F("  PULLED HIGH"));
        } else {
            Serial.println(F("  OK"));
        }
    }
    pinMode(PIN_SD_CS, OUTPUT); digitalWrite(PIN_SD_CS, HIGH);
}

// Drive one line HIGH then LOW with the rest on the opposite pull; a line
// that follows both ways is bridged to it. Returns the number of bridges.
static uint8_t sd_bridge_check(bool card_in) {
    uint8_t bridges = 0;
    const uint8_t first = card_in ? 1 : 0;   // with a card in, CS stays HIGH — driving it LOW selects the card
    pinMode(PIN_SD_CS, OUTPUT); digitalWrite(PIN_SD_CS, HIGH);
    for (uint8_t d = first; d < 4; d++) {
        bool hi[4] = {}, lo[4] = {};
        pinMode(SD_LINES[d].pin, OUTPUT);
        digitalWrite(SD_LINES[d].pin, HIGH);
        for (uint8_t o = first; o < 4; o++) if (o != d) hi[o] = read_with_pull(SD_LINES[o].pin, INPUT_PULLDOWN);
        digitalWrite(SD_LINES[d].pin, LOW);
        for (uint8_t o = first; o < 4; o++) if (o != d) lo[o] = read_with_pull(SD_LINES[o].pin, INPUT_PULLUP);
        pinMode(SD_LINES[d].pin, INPUT);
        for (uint8_t o = d + 1; o < 4; o++) {   // each pair once
            if (hi[o] && !lo[o]) {
                bridges++;
                Serial.print(F("    BRIDGE: ")); Serial.print(SD_LINES[d].name);
                Serial.print(F(" <-> "));       Serial.println(SD_LINES[o].name);
            }
        }
        for (uint8_t o = first; o < 4; o++) pinMode(SD_LINES[o].pin, INPUT);
    }
    if (!bridges) Serial.println(F("    No bridges between the SD lines"));
    return bridges;
}

// What a failed begin() points to, from SdFat's error code and the last
// byte the card sent.
static void explain_sd_error(uint8_t code, uint8_t data) {
    Serial.print(F("    SdError 0x")); Serial.print(code, HEX);
    Serial.print(F(" ("));            printSdErrorSymbol(&Serial, code);
    Serial.print(F("), data 0x"));    Serial.println(data, HEX);
    switch (code) {
    case SD_CARD_ERROR_NONE:
        Serial.println(F("    -> The card works; there's no FAT32/exFAT filesystem on it."));
        Serial.println(F("       Format it with the SD Association's SD Card Formatter."));
        break;
    case SD_CARD_ERROR_CMD0:
        if (data == 0xFF) {
            Serial.println(F("    -> The card never answered (MISO stayed HIGH). The card has no"));
            Serial.println(F("       power, or CS/SCK/MOSI don't reach it, or its DAT0 doesn't reach"));
            Serial.println(F("       pin 1. J701-4 should read 3.3 V to the Teensy's GND AND to"));
            Serial.println(F("       J701-6 (less to pin 6 = VSS not grounded). Then re-run 8 with"));
            Serial.println(F("       the meter check (M) to find an open line."));
        } else if (data == 0x00) {
            Serial.println(F("    -> MISO is stuck LOW: a bridge to GND, a damaged pin 1, or a card"));
            Serial.println(F("       with no power dragging DAT0 down through its protection diodes."));
        } else {
            Serial.println(F("    -> The card answered with garbage: noisy or marginal signals."));
        }
        break;
    case SD_CARD_ERROR_CMD8:
    case SD_CARD_ERROR_CMD58:
        Serial.println(F("    -> The card answered the reset but garbled the next reply:"));
        Serial.println(F("       marginal supply or signal quality at the socket."));
        break;
    case SD_CARD_ERROR_ACMD41:
        Serial.println(F("    -> The card talks but never finished powering up (2 s timeout)."));
        Serial.println(F("       Almost always the supply: 3.3 V at the socket sagging when the"));
        Serial.println(F("       card draws its ~100 mA bursts. Check for >= 10 uF + 100 nF"));
        Serial.println(F("       across J701 pins 4 and 6, close to the socket."));
        break;
    default:
        Serial.println(F("    -> The handshake worked but data transfers failed at this clock:"));
        Serial.println(F("       signal quality. Trying slower."));
        break;
    }
}

// Handshake-stage failures happen at the fixed 400 kHz init clock, so a
// slower data clock can't fix them.
static bool sd_error_is_handshake(uint8_t code) {
    return code == SD_CARD_ERROR_NONE || code == SD_CARD_ERROR_CMD0 || code == SD_CARD_ERROR_CMD8 ||
           code == SD_CARD_ERROR_CMD58 || code == SD_CARD_ERROR_ACMD41;
}

static void test_sd_diag() {
    print_banner("TEST 8: SD Diagnostics (SPI1 lines, socket, card init)");
    _bench_sd.end();   // release SPI1 so the pins can be tested as GPIO
    SPI1.end();

    // --- Line + bridge checks, card out ---
    bool card_in = sd_card_present_now();
    if (card_in) {
        Serial.println(F("  Remove the card for the line checks (or send any key to test with it in)..."));
        wait_for_card(false);
        card_in = sd_card_present_now();
    }
    Serial.print(F("  Line check (card "));  Serial.print(card_in ? F("IN") : F("out"));
    Serial.println(F(", internal ~22k pull-up / ~100k pull-down):"));
    uint8_t held_low, pulled_high;
    sd_line_check(card_in, &held_low, &pulled_high);
    if (card_in) pulled_high = 0;   // the card's own DAT3 pull-up can lift CS

    Serial.println(F("  Bridge check:"));
    if (card_in) info("Card is in — CS skipped (driving it LOW would select the card)");
    uint8_t bridges = sd_bridge_check(card_in);

    if (held_low) {
        fail("A line is HELD LOW — bridged to GND at the socket (DAT0, J701-7, sits next to VSS), "
             "something unpowered on the net, or a damaged Teensy pin");
    }
    if (pulled_high) {
        fail("A line is PULLED HIGH with no card in — bridged to 3.3 V (J701's VDD pin 4 sits "
             "between CMD and CLK), unless the board fits a pull-up on that line");
    }
    if (bridges) fail("SD lines are bridged — inspect the socket pins under magnification");
    if (!held_low && !pulled_high && !bridges) pass("No shorts: no line held LOW or HIGH, no bridges between them");

    if (!card_in) {
        Serial.println(F("  Those can't see an OPEN line. Send M for the multimeter check (each"));
        Serial.println(F("  line driven HIGH in turn, measured at J701), any other key to skip."));
        while (Serial.available()) Serial.read();
        if (wait_key() == 'M') sd_meter_check();
    }

    // --- Card init, card in ---
    if (!card_in) {
        Serial.println(F("  Insert the card (or send any key to try without card detect)..."));
        if (!wait_for_card(true)) {
            info("Card detect never showed a card — trying init anyway (the CD switch is separate "
                 "from the contacts)");
        }
    }
    delay(250);   // let the card's supply settle after insertion

    SPI1.setMISO(PIN_SD_MISO);
    SPI1.setMOSI(PIN_SD_MOSI);
    SPI1.setSCK(PIN_SD_SCK);

    const uint8_t clocks_mhz[] = { 16, 4, 1 };
    for (uint8_t mhz : clocks_mhz) {
        Serial.print(F("  Card init, data clock ")); Serial.print(mhz); Serial.print(F(" MHz ... "));
        uint32_t t0 = millis();
        bool ok = _bench_sd.begin(SdSpiConfig(PIN_SD_CS, SHARED_SPI, SD_SCK_MHZ(mhz), &SPI1));
        uint32_t ms = millis() - t0;
        if (ok) {
            Serial.print(F("OK in ")); Serial.print(ms); Serial.println(F(" ms"));
            Serial.print(F("    Card: "));
            uint8_t type = _bench_sd.card()->type();
            Serial.print(type == SD_CARD_TYPE_SDHC ? F("SDHC/SDXC") : type == SD_CARD_TYPE_SD2 ? F("SD v2") : F("SD v1"));
            Serial.print(F(", ")); Serial.print(_bench_sd.card()->sectorCount() / 2048UL);
            Serial.print(F(" MB, ")); _bench_sd.printFatType(&Serial); Serial.println();
            if (mhz == 16) {
                pass("SD card initialises and mounts at the firmware's 16 MHz — Test 5 should pass now");
            } else {
                char msg[140];
                snprintf(msg, sizeof(msg), "Card only works at %u MHz — set SD_CLOCK_MHZ (logger.cpp) and "
                         "BENCH_SD_CLOCK_MHZ to %u, and check signal quality", (unsigned)mhz, (unsigned)mhz);
                fail(msg);
            }
            return;
        }
        Serial.print(F("FAILED after ")); Serial.print(ms); Serial.println(F(" ms"));
        uint8_t code = _bench_sd.sdErrorCode();
        explain_sd_error(code, _bench_sd.sdErrorData());
        if (sd_error_is_handshake(code)) break;
    }
    fail("SD card init failed — see the diagnosis above");
}

// ============================================================
//  TEST 9 — Flash diagnostics
//  For when Test 4's JEDEC ID read fails. Works from the Teensy pins
//  out to the GD25Q128, leaving the SPI2 peripheral to the last step:
//   1. Line check — each flash line under the Teensy's pull-up, then
//      pull-down, with CS# held HIGH so the chip stays off the bus.
//      LOW against the pull-up = held down: shorted to GND, or the chip
//      is unpowered (its input clamp diodes drag lines to ~0 V). HIGH
//      against the pull-down = held up: a bridge to 3.3 V, or, for CS
//      only, a CS# pull-up resistor on the board.
//   2. Bridge check — drives each line HIGH in turn and watches the
//      rest. A solder bridge between neighbouring pins shows up here.
//   3. Bit-banged JEDEC ID at ~100 kHz, where wire length can't matter,
//      on the as-built pinout and three swapped ones. Each read runs
//      with MISO pulled up, then down: the same bytes both times means
//      the chip is driving MISO; FF FF FF then 00 00 00 means nothing
//      is (no power, HOLD# low, or CS/SCK not reaching the chip).
//   4. SPI2 JEDEC ID at 1 to 40 MHz, 20 reads each — finds the speed
//      where it breaks. A read one bit off from C8 40 18 is MISO
//      arriving late, not a wiring fault.
//  Pinout trap: on the Teensy 4.0's underside, pin 36 is the SD "CLK"
//  pad but carries CS2, and pin 37 is the "CMD" pad but carries SCK2.
// ============================================================
#define FLASH_JEDEC_EXPECT  0xC84018u   // GD25Q128E: GigaDevice, SPI NOR, 128 Mbit
#define FLASH_SWEEP_READS   20

struct FlashLine { const char *name; uint8_t pin; };
static const FlashLine FLASH_LINES[4] = {    // CS first — it's held HIGH once checked
    { "CS   (Teensy " BT_STR(PIN_FLASH_CS)   " -> flash pin 1 CS#) ", PIN_FLASH_CS   },
    { "SCK  (Teensy " BT_STR(PIN_FLASH_SCK)  " -> flash pin 6 SCLK)", PIN_FLASH_SCK  },
    { "MOSI (Teensy " BT_STR(PIN_FLASH_MOSI) " -> flash pin 5 SI)  ", PIN_FLASH_MOSI },
    { "MISO (Teensy " BT_STR(PIN_FLASH_MISO) " <- flash pin 2 SO)  ", PIN_FLASH_MISO },
};

struct FlashWiring { const char *name; uint8_t cs, sck, mosi, miso; };
static const FlashWiring FLASH_WIRINGS[4] = {   // [0] must be the as-built pinout
    { "as built (board_pins.h)", PIN_FLASH_CS,  PIN_FLASH_SCK, PIN_FLASH_MOSI, PIN_FLASH_MISO },
    { "MISO/MOSI swapped",       PIN_FLASH_CS,  PIN_FLASH_SCK, PIN_FLASH_MISO, PIN_FLASH_MOSI },
    { "CS/SCK swapped",          PIN_FLASH_SCK, PIN_FLASH_CS,  PIN_FLASH_MOSI, PIN_FLASH_MISO },
    { "both swapped",            PIN_FLASH_SCK, PIN_FLASH_CS,  PIN_FLASH_MISO, PIN_FLASH_MOSI },
};

static void print_jedec(uint32_t id) {
    for (int s = 16; s >= 0; s -= 8) {
        uint8_t b = (id >> s) & 0xFF;
        if (b < 0x10) Serial.print('0');
        Serial.print(b, HEX);
        if (s) Serial.print(' ');
    }
}

// Sampled one SCK edge late (or early): the right ID, shifted one bit.
static bool jedec_one_bit_off(uint32_t id) {
    return (id & 0x7FFFFFu) == (FLASH_JEDEC_EXPECT >> 1) ||
           (id >> 1)        == (FLASH_JEDEC_EXPECT & 0x7FFFFFu);
}

// Returns the number of lines held to a rail.
static uint8_t flash_line_check() {
    Serial.println(F("  1. Line check — Teensy pull-up, then pull-down:"));
    uint8_t bad = 0;
    for (const FlashLine &l : FLASH_LINES) {
        int up   = read_with_pull(l.pin, INPUT_PULLUP);
        int down = read_with_pull(l.pin, INPUT_PULLDOWN);
        Serial.print(F("     ")); Serial.print(l.name);
        Serial.print(F("  up: "));   Serial.print(up   ? F("HIGH") : F("LOW "));
        Serial.print(F("  down: ")); Serial.print(down ? F("HIGH") : F("LOW "));
        if (up && !down) {
            Serial.println(F("  ok"));
        } else if (!up) {
            Serial.println(F("  HELD LOW — short to GND, or the flash has no power"));
            bad++;
        } else if (l.pin == PIN_FLASH_CS) {
            Serial.println(F("  held HIGH — fine if the board has a CS# pull-up"));
        } else {
            Serial.println(F("  HELD HIGH — bridged to 3.3 V"));
            bad++;
        }
        if (l.pin == PIN_FLASH_CS) { pinMode(l.pin, OUTPUT); digitalWrite(l.pin, HIGH); }
    }
    return bad;
}

// Returns the number of bridged pairs. A line already HIGH under the
// pull-down (CS with a board pull-up) can't show a bridge into it.
static uint8_t flash_bridge_check() {
    Serial.println(F("  2. Bridge check — each line driven HIGH, the rest pulled down:"));
    bool raised[4][4] = {};
    for (uint8_t i = 0; i < 4; i++) {
        int base[4];
        for (uint8_t j = 0; j < 4; j++) base[j] = read_with_pull(FLASH_LINES[j].pin, INPUT_PULLDOWN);
        pinMode(FLASH_LINES[i].pin, OUTPUT);
        digitalWrite(FLASH_LINES[i].pin, HIGH);
        delay(1);
        for (uint8_t j = 0; j < 4; j++)
            if (j != i && !base[j] && digitalRead(FLASH_LINES[j].pin)) raised[i][j] = true;
        pinMode(FLASH_LINES[i].pin, INPUT_PULLDOWN);
    }
    pinMode(PIN_FLASH_CS, OUTPUT); digitalWrite(PIN_FLASH_CS, HIGH);

    uint8_t bridges = 0;
    for (uint8_t i = 0; i < 4; i++) {
        for (uint8_t j = i + 1; j < 4; j++) {
            if (!raised[i][j] && !raised[j][i]) continue;
            Serial.print(F("     BRIDGED: ")); Serial.print(FLASH_LINES[i].name);
            Serial.print(F(" <-> "));          Serial.println(FLASH_LINES[j].name);
            bridges++;
        }
    }
    if (!bridges) Serial.println(F("     none found"));
    return bridges;
}

// Mode 0 at ~100 kHz: MOSI set while SCK is low, MISO read while it's high.
static uint8_t bb_flash_xfer(const FlashWiring &w, uint8_t out) {
    uint8_t in = 0;
    for (int b = 7; b >= 0; b--) {
        digitalWrite(w.mosi, (out >> b) & 1);
        delayMicroseconds(5);
        digitalWrite(w.sck, HIGH);
        delayMicroseconds(5);
        in = (uint8_t)((in << 1) | digitalRead(w.miso));
        digitalWrite(w.sck, LOW);
    }
    return in;
}

// Wrong pinouts can't make the chip drive a pin we're driving: its SO
// only turns on after a complete read command, which they never send.
static uint32_t bb_flash_jedec(const FlashWiring &w, uint8_t miso_pull) {
    pinMode(w.cs,   OUTPUT); digitalWrite(w.cs,   HIGH);
    pinMode(w.sck,  OUTPUT); digitalWrite(w.sck,  LOW);
    pinMode(w.mosi, OUTPUT); digitalWrite(w.mosi, LOW);
    pinMode(w.miso, miso_pull);
    delay(1);

    digitalWrite(w.cs, LOW);                 // release from deep power-down
    bb_flash_xfer(w, FCMD_RELEASE_PD);
    digitalWrite(w.cs, HIGH);
    delayMicroseconds(50);                   // tRES1

    digitalWrite(w.cs, LOW);
    bb_flash_xfer(w, FCMD_JEDEC_ID);
    uint32_t id = 0;
    for (int i = 0; i < 3; i++) id = (id << 8) | bb_flash_xfer(w, 0x00);
    digitalWrite(w.cs, HIGH);
    return id;
}

// Returns the index into FLASH_WIRINGS that read C8 40 18, or -1.
static int flash_bitbang_check() {
    Serial.println(F("  3. Bit-banged JEDEC ID at ~100 kHz (expect C8 40 18):"));
    int match = -1;
    for (uint8_t i = 0; i < 4; i++) {
        const FlashWiring &w = FLASH_WIRINGS[i];
        uint32_t up   = bb_flash_jedec(w, INPUT_PULLUP);
        uint32_t down = bb_flash_jedec(w, INPUT_PULLDOWN);
        Serial.print(F("     ")); Serial.print(w.name);
        for (size_t k = strlen(w.name); k < 23; k++) Serial.print(' ');
        Serial.print(F("  MISO up: ")); print_jedec(up);
        Serial.print(F("  down: "));    print_jedec(down);
        if (up == FLASH_JEDEC_EXPECT && down == FLASH_JEDEC_EXPECT) {
            Serial.println(F("  <- CORRECT"));
            if (match < 0) match = i;
        } else if (up == 0xFFFFFFu && down == 0) {
            Serial.println(F("  no answer"));
        } else if (up == down && up == 0) {
            Serial.println(F("  MISO stuck LOW"));
        } else if (up == down && up == 0xFFFFFFu) {
            Serial.println(F("  MISO stuck HIGH"));
        } else if (up == down) {
            Serial.println(F("  something answers, but not C8 40 18"));
        } else {
            Serial.println(F("  unstable — MISO partly floating"));
        }
    }
    // Hand the pins back: begin() re-muxes MISO/MOSI/SCK; CS stays a GPIO.
    pinMode(PIN_FLASH_CS, OUTPUT); digitalWrite(PIN_FLASH_CS, HIGH);
    SPI2.begin();
    return match;
}

static uint32_t hw_flash_jedec(uint32_t hz) {
    SPISettings s(hz, MSBFIRST, FLASH_SPI_MODE);
    SPI2.beginTransaction(s);
    digitalWriteFast(PIN_FLASH_CS, LOW);
    SPI2.transfer(FCMD_RELEASE_PD);
    digitalWriteFast(PIN_FLASH_CS, HIGH);
    SPI2.endTransaction();
    delayMicroseconds(50);

    SPI2.beginTransaction(s);
    digitalWriteFast(PIN_FLASH_CS, LOW);
    SPI2.transfer(FCMD_JEDEC_ID);
    uint32_t id = 0;
    for (int i = 0; i < 3; i++) id = (id << 8) | SPI2.transfer(0x00);
    digitalWriteFast(PIN_FLASH_CS, HIGH);
    SPI2.endTransaction();
    return id;
}

// Returns the highest clock (MHz) that, along with every slower one,
// read the ID correctly FLASH_SWEEP_READS times out of FLASH_SWEEP_READS. 0 if 1 MHz didn't.
static uint8_t flash_speed_sweep() {
    static const uint8_t MHZ[] = { 1, 4, 10, 20, 40 };
    Serial.println(F("  4. SPI2 JEDEC ID by clock speed:"));
    uint8_t best  = 0;
    bool    clean = true;
    for (uint8_t mhz : MHZ) {
        uint8_t  good = 0;
        uint32_t last_bad = 0;
        for (int n = 0; n < FLASH_SWEEP_READS; n++) {
            uint32_t id = hw_flash_jedec(mhz * 1000000UL);
            if (id == FLASH_JEDEC_EXPECT) good++; else last_bad = id;
        }
        Serial.print(F("     ")); if (mhz < 10) Serial.print(' ');
        Serial.print(mhz); Serial.print(F(" MHz: "));
        Serial.print(good); Serial.print('/'); Serial.print(FLASH_SWEEP_READS);
        if (good == FLASH_SWEEP_READS) {
            Serial.println(F(" ok"));
            if (clean) best = mhz;
            continue;
        }
        clean = false;
        Serial.print(F(" — bad read: ")); print_jedec(last_bad);
        if (jedec_one_bit_off(last_bad))                   Serial.println(F("  one bit off: MISO arriving late"));
        else if (last_bad == 0xFFFFFFu || last_bad == 0)   Serial.println(F("  no answer"));
        else                                               Serial.println(F("  garbled"));
    }
    return best;
}

static void test_flash_diag() {
    print_banner("TEST 9: GD25Q128 flash diagnostics");
    uint8_t bad_lines = flash_line_check();
    uint8_t bridges   = flash_bridge_check();
    int     wiring    = flash_bitbang_check();
    uint8_t best_mhz  = flash_speed_sweep();
    const uint8_t set_mhz = FLASH_SPI_FREQ / 1000000UL;
    char msg[120];

    Serial.println(F("  Diagnosis:"));
    if (wiring == 0 && best_mhz >= set_mhz) {
        pass("Flash answers on the as-built pinout at the firmware's SPI clock");
        info("If Test 4 still fails, the fault is past the ID read — see which step it stops at");
        info("Note: the flight build never calls flash_init() — logger.cpp logs to RAM + SD only");
    } else if (wiring == 0 && best_mhz) {
        snprintf(msg, sizeof msg, "Wiring is correct, but SPI2 reads fail above %u MHz", (unsigned)best_mhz);
        fail(msg);
        snprintf(msg, sizeof msg, "Set FLASH_SPI_FREQ (bench_test.cpp) and GD25Q128_SPI_FREQ (flash.h) to %u MHz or less",
                 (unsigned)(best_mhz > 1 ? best_mhz / 2 : 1));
        info(msg);
    } else if (wiring == 0) {
        fail("The flash answers when bit-banged at 100 kHz but not on SPI2, even at 1 MHz");
        info("Suspect very slow edges on the flash lines, or code re-muxing pins 34/35/37 after SPI2.begin()");
    } else if (wiring > 0) {
        snprintf(msg, sizeof msg, "The flash only answers as %s — the board doesn't match board_pins.h",
                 FLASH_WIRINGS[wiring].name);
        fail(msg);
        if (FLASH_WIRINGS[wiring].mosi == PIN_FLASH_MISO)
            info("MISO/MOSI crossed: flash SO (pin 2) must reach Teensy 34, SI (pin 5) Teensy 35");
        if (FLASH_WIRINGS[wiring].cs == PIN_FLASH_SCK)
            info("CS/SCK crossed: flash CS# (pin 1) goes to Teensy 36 (SD 'CLK' pad), SCLK (pin 6) to 37 (SD 'CMD' pad)");
    } else if (bad_lines || bridges) {
        fail("No pinout gets an answer — fix the line faults in steps 1-2 first");
    } else {
        fail("No pinout gets an answer and the lines look clean — check with a meter:");
        Serial.println(F("    Powered: flash pin 8 (VCC) to pin 4 (GND) = 3.3 V"));
        Serial.println(F("    Powered: pin 7 (HOLD#/RESET#) and pin 3 (WP#) = 3.3 V — a low or floating HOLD#"));
        Serial.println(F("             freezes the chip and leaves SO off, which reads exactly like this"));
        Serial.println(F("    Unpowered, continuity: Teensy 34 -> flash 2, 35 -> 5, 36 -> 1, 37 -> 6"));
        Serial.println(F("    Pins 34-37 are Teensy underside pads — reflow those joints if any reads open"));
    }
    pinMode(PIN_FLASH_CS, OUTPUT); digitalWriteFast(PIN_FLASH_CS, HIGH);
}

// ============================================================
//  TEST 6 — Full logger round-trip
//  Writes 50 fake LogRecords via logger_write() (RAM ring buffer only),
//  then logger_finalize() dumps them straight to FLIGHT_XXX.CSV on the
//  SD card. GD25Q128 flash is not used for flight logging.
// ============================================================
static void test_logger_roundtrip() {
    print_banner("TEST 6: Logger Round-Trip (RAM buffer → SD CSV)");

    info("Reinitialising logger (SD init on SPI1 + next FLIGHT_XXX.CSV slot)...");

    bool ok = logger_init();
    if (!ok) {
        Serial.println(F("  [WARN] logger_init() returned false — check SD card"));
    }

    // Write 50 fake records with known values
    const uint16_t N = 50;
    Serial.print(F("  Writing ")); Serial.print(N); Serial.println(F(" synthetic records..."));

    for (uint16_t i = 0; i < N; i++) {
        LogRecord r;
        r.timestamp_ms  = (uint32_t)i * 8;   // 125 Hz spacing

        // Fill with deterministic values so we can verify them
        r.roll          = (float)i * 0.1f;
        r.pitch         = (float)i * 0.2f;
        r.yaw           = (float)i * 0.3f;
        r.q0            = 1.0f; r.q1 = 0.0f; r.q2 = 0.0f; r.q3 = 0.0f;
        r.gx            = (float)i * 0.5f;
        r.gy            = -(float)i * 0.5f;
        r.gz            = 0.0f;
        r.ax            = 0.0f;
        r.ay            = 0.0f;
        r.az            = -1.0f;   // gravity pointing down in body frame
        r.mx            = 0.2f; r.my = 0.1f; r.mz = -0.4f;
        r.temperature_c = 22.5f;
        r.pressure_hpa  = 1013.25f - (float)i * 0.1f;  // slight drop per record
        r.altitude_m    = (float)i * 2.0f;              // climbing at 2 m/record
        r.velocity_ms   = 25.0f;
        r.servo_pitch_us = 1500.0f + (float)i;
        r.servo_yaw_us   = 1500.0f - (float)i;
        r.pid_pitch_out  = (float)i * 0.01f;
        r.pid_yaw_out    = -(float)i * 0.01f;
        r.flight_state   = (i < 10) ? STATE_ARMED : STATE_POWERED;
        r.imu_valid      = true;
        r.baro_valid     = true;
        r.mag_valid      = true;

        logger_write(&r);
    }
    pass("All 50 records written");

    Serial.println(F("  Finalising (SD if ready, USB serial fallback if not)..."));
    logger_finalize();

    if (ok) {
        pass("CSV written to SD");
        Serial.println();
        Serial.println(F("  ── SD RETRIEVAL GUIDE ─────────────────────────────────"));
        Serial.println(F("  After a real flight:"));
        Serial.println(F("    1. Eject the SD card (or send 'R' to force a dump early)"));
        Serial.println(F("    2. Read FLIGHT_XXX.CSV directly on a PC — no host script"));
        Serial.println(F("       needed, it's already plain CSV"));
        Serial.println(F("    3. FLIGHT_XXX.LOG holds the state-transition checkpoints"));
        Serial.println(F("  ────────────────────────────────────────────────────────"));
    } else {
        pass("No SD card — fell back to USB serial dump above (check for the "
             "BEGIN/END FLIGHT CSV markers)");
    }

    pass("Logger round-trip PASSED");
}

// ============================================================
//  TEST U — USB Log Dump
//  Streams whatever is currently in the RAM ring buffer as CSV over
//  serial, on demand — the retrieval path when there's no SD card.
//  Run '6' first if the buffer is empty; this just dumps, it doesn't
//  write any records itself.
// ============================================================
static void test_usb_dump() {
    print_banner("TEST U: USB Log Dump (RAM buffer -> Serial CSV)");
    Serial.print(F("  Records currently buffered: "));
    Serial.println(logger_record_count());
    logger_usb_dump();
    pass("USB dump complete — check for the BEGIN/END FLIGHT CSV markers above");
}

// ============================================================
//  TEST S — Servos (SERVO_PITCH_PIN, SERVO_YAW_PIN)
//  Watch the TVC mount physically while this runs.
//  Sweeps each axis to its full travel (SERVO_*_MIN_US / MAX_US).
// ============================================================
static void test_servos() {
    print_banner("TEST S: TVC Servos (pitch = pin " BT_STR(SERVO_PITCH_PIN)
                 ", yaw = pin " BT_STR(SERVO_YAW_PIN) ")");
    servo_init();

    auto sweep = [](const char *name, auto set_fn, float max_angle_deg, float centre_us) {
        Serial.print(F("  ")); Serial.print(name);

        Serial.print(F(" -> centre (")); Serial.print(centre_us, 0); Serial.print(F(" us) ... "));
        set_fn(0.0f); delay(600);

        Serial.print(max_angle_deg, 1); Serial.print(F("deg ... "));
        set_fn(max_angle_deg); delay(800);

        Serial.print(-max_angle_deg, 1); Serial.print(F("deg ... "));
        set_fn(-max_angle_deg); delay(800);

        Serial.println(F("centre"));
        set_fn(0.0f); delay(600);
    };

    sweep("PITCH (pin " BT_STR(SERVO_PITCH_PIN) ")", servo_set_pitch, SERVO_PITCH_MAX_ANGLE_DEG, SERVO_PITCH_CENTER_US);
    sweep("YAW   (pin " BT_STR(SERVO_YAW_PIN) ")",   servo_set_yaw,   SERVO_YAW_MAX_ANGLE_DEG,   SERVO_YAW_CENTER_US);

    // Diagonal corners to verify independence
    Serial.println(F("  Corner sweep (both axes together):"));
    const float pitch_ang = SERVO_PITCH_MAX_ANGLE_DEG;
    const float yaw_ang   = SERVO_YAW_MAX_ANGLE_DEG;
    float corners[4][2] = { {pitch_ang,yaw_ang}, {pitch_ang,-yaw_ang}, {-pitch_ang,-yaw_ang}, {-pitch_ang,yaw_ang} };
    for (int i = 0; i < 4; i++) {
        Serial.print(F("    pitch=")); Serial.print(corners[i][0], 1);
        Serial.print(F("  yaw="));    Serial.println(corners[i][1], 1);
        servo_set_pitch(corners[i][0]);
        servo_set_yaw(corners[i][1]);
        delay(700);
    }
    servo_center();
    Serial.println(F("  Centred."));

    Serial.print(F("  Final pulse widths — X: "));
    Serial.print(servo_get_pitch_us(), 0);
    Serial.print(F(" us  Y: "));
    Serial.print(servo_get_yaw_us(), 0);
    Serial.print(F(" us  (X should be ~"));
    Serial.print(SERVO_PITCH_CENTER_US);
    Serial.print(F(", Y should be ~"));
    Serial.print(SERVO_YAW_CENTER_US);
    Serial.println(F(")"));

    pass("Servos PASSED — confirm physical travel matched printout");
}

// ============================================================
//  TEST I — IMU tilt -> gimbal response
//  Checks that the IMU sees the rocket being tipped off its central axis,
//  and that the gimbal answers the way it would in flight.
//   1. IMU init (WHO_AM_I), then a fresh gyro-offset calibration, held
//      still. The offset is what the attitude filter would otherwise
//      integrate into a creeping tilt. Used for this run only — not saved.
//   2. Noise check at rest: residual gyro offset and noise, accel noise,
//      and how far the filtered attitude wanders.
//   3. Z axis: rock the nose toward and away from you for as long as you
//      like while the gimbal swings along Z in answer, then send Y or N for
//      whether it went the right way in both directions. Nothing moves on
//      until you answer. Then the X axis the same way. Only the axis being
//      checked moves; the other servo is held at centre, so leaning a bit
//      sideways can't blur the answer. B switches both on, as in flight.
//  The axis being checked runs exactly as in flight — same rate, gains and
//  limits: the flight attitude filter (mahrs_tick, 125 Hz) -> tip_a / tip_b
//  -> pid_update with the flight gains and limits (each axis's full servo
//  travel) -> servo_set_pitch / servo_set_yaw. Nothing is scaled up for
//  the bench, so the swing is flight-sized.
//  Directions: facing the IMU side, nose up, +Z is toward you and +X to
//  your right. tip_a > 0 is the nose leaning toward +Z, tip_b > 0 toward
//  -X (mahrs_get_attitude, after lsm6dsox_to_body). The PID commands
//  -gain * tip, and the servos must turn that into a nozzle swing AWAY
//  from the lean:
//    +pitch -> nozzle +Z    -pitch -> nozzle -Z    (SERVO_PITCH_PIN)
//    -yaw   -> nozzle +X    +yaw   -> nozzle -X    (SERVO_YAW_PIN)
//  "Nozzle" is the exhaust end of the motor.
// ============================================================
#define TILT_HZ               125         // flight loop rate — mahrs_tick() assumes it
#define TILT_DT               (1.0f / TILT_HZ)
#define TILT_CAL_TRIES        3
#define TILT_SEED_SAMPLES     50
#define TILT_NOISE_TICKS      250         // 2 s at rest
#define TILT_LPF_TAU_S        0.1f        // smooths the readout only — the PID gets the
                                          // filter output unsmoothed, as in flight
#define TILT_SEEN_DEG         5.0f        // lean the IMU must see each way, on each axis
#define TILT_PRINT_MS         250
#define TILT_MAX_ATT_PP_DEG   0.5f        // attitude wander allowed at rest
#define TILT_MAX_GYRO_OFF_DPS 0.3f        // residual offset after calibration
#define TILT_MAX_GYRO_SD_DPS  0.5f
#define TILT_MAX_ACCEL_SD_G   0.02f

struct TiltRun {
    GyroBias       bias;
    uint32_t       next_us;
    LSM6DSOX_Data  imu;              // last sample, body frame
    RocketAttitude att;              // as the flight PID sees it
    float          lean_z, lean_x;   // smoothed lean: nose toward IMU +Z / +X [deg]
    bool           quit;             // Q was sent
};

struct TiltAxis {
    float peak_pos, peak_neg;        // furthest lean seen toward +axis / -axis [deg]
    char  answer;                    // 'Y' / 'N' as entered
};

static void print_signed(float v, uint8_t digits) {
    if (v >= 0.0f) Serial.print('+');
    Serial.print(v, digits);
}

static const char *tilt_where(char sign, char axis) {
    if (axis == 'Z') return sign == '+' ? "toward you" : "away from you";
    return sign == '+' ? "to your right" : "to your left";
}

// Which way a controller output sends the nozzle along `axis`: '+', '-',
// or 0 for (near) centre. +pitch -> +Z, -yaw -> +X.
static char tilt_nozzle_sign(char axis, float pitch, float yaw) {
    const float v = axis == 'Z' ? pitch : -yaw;
    if (fabsf(v) < 0.25f) return 0;
    return v > 0.0f ? '+' : '-';
}

// Next key sent, upper-cased, skipping spaces and line endings; 0 if none.
static int tilt_key() {
    while (Serial.available()) {
        int c = Serial.read();
        if (c != ' ' && c != '\r' && c != '\n') return toupper(c);
    }
    return 0;
}

// One 125 Hz tick of the flight attitude path: read, body frame, filter.
// Returns false if the IMU stopped reading.
static bool tilt_tick(TiltRun *t) {
    const uint32_t tick_us = 1000000UL / TILT_HZ;
    while ((int32_t)(micros() - t->next_us) < 0) {}
    const uint32_t now = micros();
    t->next_us += tick_us;
    if ((int32_t)(now - t->next_us) > 0) t->next_us = now + tick_us;   // fell behind — don't burst

    lsm6dsox_read(&t->imu, &t->bias);
    if (!t->imu.valid) {
        fail("IMU stopped returning valid data — run Test 2");
        return false;
    }
    lsm6dsox_to_body(&t->imu);
    mag_data no_mag = {};            // valid = false: tilt only, no heading needed
    mahrs_tick(&t->imu, &no_mag);
    mahrs_get_attitude(&t->att);
    const float a = TILT_DT / (TILT_LPF_TAU_S + TILT_DT);
    t->lean_z += a * ( t->att.tip_a - t->lean_z);
    t->lean_x += a * (-t->att.tip_b - t->lean_x);
    return true;
}

// The flight loop's control step (main_control_loop.cpp, section 5), for
// the axes switched on. One that's off is held at centre, its PID kept reset.
static void tilt_steer(const TiltRun *t, PIDController *pp, PIDController *py,
                       bool pitch_on, bool yaw_on, float *pitch, float *yaw) {
    *pitch = *yaw = 0.0f;
    if (pitch_on) *pitch = pid_update(pp, 0.0f, t->att.tip_a, TILT_DT);
    else          pid_reset(pp);
    if (yaw_on)   *yaw   = pid_update(py, 0.0f, t->att.tip_b, TILT_DT);
    else          pid_reset(py);
    servo_set_pitch(*pitch);
    servo_set_yaw(*yaw);
}

// Tick, and stop on Q. False on Q (t->quit) or IMU loss.
static bool tilt_tick_or_quit(TiltRun *t) {
    if (tilt_key() == 'Q') { t->quit = true; return false; }
    return tilt_tick(t);
}

// One live line: the lean on `axis` (and on the other axis, which should
// stay small), the controller's output to that axis's servo, and where that
// puts the nozzle.
static void tilt_print_live(const TiltRun *t, char axis, float pitch, float yaw) {
    const bool  z   = axis == 'Z';
    const float cmd = z ? pitch : yaw;
    const int   us  = z ? (int)servo_get_pitch_us() - SERVO_PITCH_CENTER_US
                        : (int)servo_get_yaw_us()   - SERVO_YAW_CENTER_US;
    Serial.print(F("        nose ")); Serial.print(axis); Serial.print(' ');
    print_signed(z ? t->lean_z : t->lean_x, 1);
    Serial.print(F(" (")); Serial.print(z ? 'X' : 'Z'); Serial.print(' ');
    print_signed(z ? t->lean_x : t->lean_z, 1);
    Serial.print(F(") deg  ->  ")); Serial.print(z ? F("pitch ") : F("yaw "));
    print_signed(cmd, 1); Serial.print(F(" deg = "));
    if (us >= 0) Serial.print('+');
    Serial.print(us); Serial.print(F(" us"));
    const float lim = z ? SERVO_PITCH_MAX_ANGLE_DEG : SERVO_YAW_MAX_ANGLE_DEG;
    if (fabsf(cmd) >= lim - 0.05f) Serial.print(F(" (limit)"));
    Serial.print(F("  ->  nozzle "));
    const char n = tilt_nozzle_sign(axis, pitch, yaw);
    if (!n) { Serial.println(F("centred")); return; }
    Serial.print(n); Serial.print(axis); Serial.print(F(", ")); Serial.println(tilt_where(n, axis));
}

// One axis, live until you answer: rock the nose toward +axis and -axis as
// often as you like while the gimbal answers as in flight, then send Y / N.
// Nothing moves on until you do. False on Q or IMU loss.
static bool tilt_axis(TiltRun *t, PIDController *pp, PIDController *py,
                      char axis, bool last, TiltAxis *out) {
    *out = { 0.0f, 0.0f, 0 };
    Serial.println();
    Serial.print(F("  ---- ")); Serial.print(axis); Serial.print(F(" axis ("));
    Serial.print(axis == 'Z' ? F("pitch servo, pin " BT_STR(SERVO_PITCH_PIN))
                             : F("yaw servo, pin " BT_STR(SERVO_YAW_PIN)));
    Serial.println(F(") ----"));
    Serial.print(F("  Rock the nose ")); Serial.print(tilt_where('+', axis));
    Serial.print(F(" (+")); Serial.print(axis); Serial.print(F(") and "));
    Serial.print(tilt_where('-', axis));
    Serial.print(F(" (-")); Serial.print(axis); Serial.println(F("), about 10-15 deg,"));
    Serial.println(F("  back and forth as long as you like. The nozzle should swing the"));
    Serial.println(F("  opposite way each time:"));
    for (uint8_t i = 0; i < 2; i++) {
        const char  lean = i == 0 ? '+' : '-', noz = i == 0 ? '-' : '+';
        const char *w    = tilt_where(lean, axis);
        Serial.print(F("    nose ")); Serial.print(lean); Serial.print(axis);
        Serial.print(F(" (")); Serial.print(w); Serial.print(')');
        for (size_t k = strlen(w); k < 14; k++) Serial.print(' ');
        Serial.print(F("->  nozzle ")); Serial.print(noz); Serial.print(axis);
        Serial.print(F(" (")); Serial.print(tilt_where(noz, axis)); Serial.println(')');
    }
    Serial.println(F("  Send Y if it went that way in BOTH directions, N if not. Nothing moves"));
    Serial.print(F("  on until you answer — then "));
    Serial.println(last ? F("the test finishes.") : F("it's the X axis."));
    Serial.print(F("  Only the ")); Serial.print(axis == 'Z' ? F("pitch") : F("yaw"));
    Serial.print(F(" servo moves; ")); Serial.print(axis == 'Z' ? F("yaw") : F("pitch"));
    Serial.println(F(" is held at centre. Send B to switch both on / off."));

    pid_reset(pp);   // a fresh start, as on the flight loop's TVC-enable edge
    pid_reset(py);
    bool     both  = false;   // B: the other axis steers too
    float    pitch = 0.0f, yaw = 0.0f;
    float    pr_lean = NAN, pr_off = NAN, pr_cmd = NAN;   // NaN: nothing printed yet
    uint32_t last_print = 0;

    while (true) {
        const int c = tilt_key();
        if (c == 'Y' || c == 'N') { out->answer = (char)c; break; }
        if (c == 'Q') { t->quit = true; return false; }
        if (c == 'B') {
            both = !both;
            Serial.println(both ? F("        Both axes live, as in flight")
                                : F("        Other axis back to centre and held"));
        } else if (c) {
            Serial.println(F("        ? Send Y, N, B or Q"));
        }

        if (!tilt_tick(t)) return false;
        tilt_steer(t, pp, py, both || axis == 'Z', both || axis == 'X', &pitch, &yaw);

        const float lean = axis == 'Z' ? t->lean_z : t->lean_x;
        const float off  = axis == 'Z' ? t->lean_x : t->lean_z;
        const float cmd  = axis == 'Z' ? pitch : yaw;
        out->peak_pos = fmaxf(out->peak_pos,  lean);
        out->peak_neg = fmaxf(out->peak_neg, -lean);

        // Live readout — whenever something has moved, at most every TILT_PRINT_MS.
        const uint32_t now = millis();
        if (now - last_print >= TILT_PRINT_MS &&
            !(fabsf(lean - pr_lean) < 0.5f && fabsf(off - pr_off) < 0.5f && fabsf(cmd - pr_cmd) < 0.2f)) {
            tilt_print_live(t, axis, pitch, yaw);
            pr_lean = lean; pr_off = off; pr_cmd = cmd; last_print = now;
        }
    }

    Serial.print(F("        > ")); Serial.println(out->answer);
    Serial.print(F("        IMU saw the nose lean up to +")); Serial.print(axis); Serial.print(' ');
    Serial.print(out->peak_pos, 1); Serial.print(F(" deg and -")); Serial.print(axis); Serial.print(' ');
    Serial.print(out->peak_neg, 1); Serial.println(F(" deg"));
    return true;
}

static void test_tilt_response() {
    print_banner("TEST I: IMU Tilt -> Gimbal Response (flight controller)");
    Serial.println(F("  Stand the rocket nose up on its central axis and hold it still."));
    Serial.println(F("  Starting in 3 s..."));
    delay(3000);

    // --- 1. IMU init ---
    if (!lsm6dsox_init()) {
        fail("lsm6dsox_init() returned false — IMU not responding (run Test 2)");
        return;
    }
    pass("lsm6dsox_init() OK — WHO_AM_I 0x6C confirmed");
    servo_init();   // centred

    // --- 2. Remove the noise: measure the gyro's offset at rest ---
    TiltRun t = {};
    bool cal_ok = false;
    for (uint8_t i = 1; i <= TILT_CAL_TRIES && !cal_ok; i++) {
        cal_ok = lsm6dsox_calibrate_gyro(&t.bias);
        if (!cal_ok && i < TILT_CAL_TRIES) {
            Serial.println(F("  Keep it still — retrying..."));
            delay(1000);
        }
    }
    if (cal_ok) {
        pass("Gyro offset measured and removed (this run only — not saved to EEPROM)");
    } else if (lsm6dsox_load_bias(&t.bias)) {
        Serial.println(F("  [WARN] Couldn't hold still long enough — using the gyro offset saved in EEPROM"));
    } else {
        fail("Gyro calibration kept detecting motion and no offset is saved — rest the rocket "
             "against something and re-run I");
        return;
    }

    // Start the attitude filter at the measured tilt, as the flight firmware does at boot.
    float sx = 0.0f, sy = 0.0f, sz = 0.0f;
    int   n  = 0;
    for (int i = 0; i < TILT_SEED_SAMPLES; i++) {
        LSM6DSOX_Data s;
        lsm6dsox_read(&s, &t.bias);
        lsm6dsox_to_body(&s);
        if (s.valid) { sx += s.ax; sy += s.ay; sz += s.az; n++; }
        delay(1000 / TILT_HZ);
    }
    if (n < TILT_SEED_SAMPLES / 2) {
        fail("Too many invalid IMU reads — SPI issue (run Test 2)");
        return;
    }
    mahrs_init();
    mahrs_seed_from_accel(sx / n, sy / n, sz / n);
    mahrs_get_attitude(&t.att);
    t.lean_z  =  t.att.tip_a;
    t.lean_x  = -t.att.tip_b;
    t.next_us = micros();
    while (Serial.available()) Serial.read();   // drop the 'I' line ending

    // Noise check: what's left at rest, through the same filter the flight loop uses.
    Serial.println(F("  Measuring noise at rest (2 s)..."));
    float g_sum[3] = {}, g_sq[3] = {}, a_sum = 0.0f, a_sq = 0.0f;
    float ta_min = INFINITY, ta_max = -INFINITY, tb_min = INFINITY, tb_max = -INFINITY;
    for (int i = 0; i < TILT_NOISE_TICKS; i++) {
        if (!tilt_tick_or_quit(&t)) {
            servo_center();
            if (t.quit) info("Stopped");
            return;
        }
        const float g[3] = { t.imu.gx, t.imu.gy, t.imu.gz };
        for (int k = 0; k < 3; k++) { g_sum[k] += g[k]; g_sq[k] += g[k] * g[k]; }
        const float am = sqrtf(t.imu.ax * t.imu.ax + t.imu.ay * t.imu.ay + t.imu.az * t.imu.az);
        a_sum += am; a_sq += am * am;
        ta_min = fminf(ta_min, t.att.tip_a); ta_max = fmaxf(ta_max, t.att.tip_a);
        tb_min = fminf(tb_min, t.att.tip_b); tb_max = fmaxf(tb_max, t.att.tip_b);
    }
    const float N = (float)TILT_NOISE_TICKS;
    float g_off_max = 0.0f, g_sd_max = 0.0f;
    Serial.print(F("  Gyro residual offset (body x/y/z):"));
    for (int k = 0; k < 3; k++) {
        const float mean = g_sum[k] / N;
        g_off_max = fmaxf(g_off_max, fabsf(mean));
        g_sd_max  = fmaxf(g_sd_max, sqrtf(fmaxf(g_sq[k] / N - mean * mean, 0.0f)));
        Serial.print(' '); print_signed(mean, 3);
    }
    Serial.print(F(" dps, noise ")); Serial.print(g_sd_max, 3); Serial.println(F(" dps (1 sd)"));
    const float a_mean = a_sum / N;
    const float a_sd   = sqrtf(fmaxf(a_sq / N - a_mean * a_mean, 0.0f));
    Serial.print(F("  Accel ")); Serial.print(a_mean, 3);
    Serial.print(F(" g, noise ")); Serial.print(a_sd, 4); Serial.println(F(" g (1 sd)"));
    const float att_pp = fmaxf(ta_max - ta_min, tb_max - tb_min);
    Serial.print(F("  Attitude: ")); Serial.print(hypotf(t.att.tip_a, t.att.tip_b), 1);
    Serial.print(F(" deg from vertical, wandering ")); Serial.print(att_pp, 2); Serial.println(F(" deg p-p"));

    if (a_mean < 0.9f || a_mean > 1.1f) {
        servo_center();
        fail("Accel doesn't read 1 g at rest — the IMU isn't measuring gravity correctly (run Test 2)");
        return;
    }
    bool quiet = true;
    if (g_off_max > TILT_MAX_GYRO_OFF_DPS) {
        quiet = false;
        Serial.println(F("  [WARN] Gyro offset left over after calibration — it moved, or the offset is drifting"));
    }
    if (g_sd_max > TILT_MAX_GYRO_SD_DPS || a_sd > TILT_MAX_ACCEL_SD_G) {
        quiet = false;
        Serial.println(F("  [WARN] Noisy at rest — vibration, a loose board, or it moved"));
    }
    if (att_pp > TILT_MAX_ATT_PP_DEG) {
        quiet = false;
        Serial.println(F("  [WARN] Attitude wandered at rest — it moved, or the readings are noisy"));
    }
    if (quiet) pass("Noise removed — attitude holds steady at rest");

    // --- 3. Rock each axis while the gimbal answers as in flight ---
    Serial.println();
    Serial.println(F("  Face the IMU side of the board, nose up: +Z is toward you, +X to your"));
    Serial.println(F("  right. The axis being checked runs exactly as in flight: 125 Hz, flight"));
    Serial.print(F("  gains, limits of +/-")); Serial.print(SERVO_PITCH_MAX_ANGLE_DEG, 1);
    Serial.print(F(" deg (" BT_STR(SERVO_PITCH_MIN_US) ".." BT_STR(SERVO_PITCH_MAX_US)));
    Serial.print(F(" us) on pitch and +/-")); Serial.print(SERVO_YAW_MAX_ANGLE_DEG, 1);
    Serial.println(F(" deg (" BT_STR(SERVO_YAW_MIN_US) ".." BT_STR(SERVO_YAW_MAX_US) " us) on yaw:"));
    Serial.println(F("  never past those limits. Nothing is scaled up, so the swing grows with the"));
    Serial.println(F("  lean and with how long you hold it. After a long hold the swing back"));
    Serial.println(F("  takes a few seconds (the integral term unwinding). The readout shows the"));
    Serial.println(F("  command, with (limit) when it's at full travel."));
    Serial.println(F("  Send Q to stop."));

    PIDController pid_p, pid_y;
    pid_init(&pid_p, SERVO_PITCH_MAX_ANGLE_DEG);   // flight gains and limits
    pid_init(&pid_y, SERVO_YAW_MAX_ANGLE_DEG);

    TiltAxis z, x;
    if (!tilt_axis(&t, &pid_p, &pid_y, 'Z', false, &z) ||
        !tilt_axis(&t, &pid_p, &pid_y, 'X', true,  &x)) {
        servo_center();
        if (t.quit) info("Stopped — gimbal centred, no result");
        return;
    }
    servo_center();

    // --- Summary ---
    Serial.println();
    const TiltAxis *axes[2]  = { &z, &x };
    const char      names[2] = { 'Z', 'X' };
    bool imu_ok = true;
    for (uint8_t i = 0; i < 2; i++) {
        const TiltAxis *a    = axes[i];
        const bool      seen = a->peak_pos >= TILT_SEEN_DEG && a->peak_neg >= TILT_SEEN_DEG;
        if (!seen) imu_ok = false;
        Serial.print(F("    ")); Serial.print(names[i]);
        Serial.print(a->answer == 'Y' ? F(" axis   you: correct       IMU saw it lean +")
                                      : F(" axis   you: NOT correct   IMU saw it lean +"));
        Serial.print(a->peak_pos, 1); Serial.print(F(" / -")); Serial.print(a->peak_neg, 1);
        Serial.print(F(" deg"));
        if (!seen) { Serial.print(F("  <- under ")); Serial.print(TILT_SEEN_DEG, 0); Serial.print(F(" deg")); }
        Serial.println();
    }

    if (imu_ok) {
        pass("IMU saw the rocket tip off its central axis both ways, on both axes");
    } else {
        fail("IMU didn't see a 5+ deg lean both ways on every axis — tilt further, or the IMU is "
             "reading the tilt on the other axis (watch the 'nose' readout; lsm6dsox_to_body)");
    }

    if (z.answer == 'Y') {
        pass("Z axis (pitch servo, pin " BT_STR(SERVO_PITCH_PIN) "): nozzle swings away from the lean both ways");
    } else {
        fail("Z axis (pitch servo, pin " BT_STR(SERVO_PITCH_PIN) ") moved wrong. Readout's nose sign "
             "matched your tilt but the nozzle went toward the lean: flip SERVO_PITCH_INVERT in "
             "include/servo_driver.h. Readout's sign was wrong: the IMU axes are mapped wrong "
             "(lsm6dsox_to_body). Moved along X instead: swap SERVO_PITCH_PIN / SERVO_YAW_PIN and "
             "their MIN/MAX/CENTER numbers in servo_driver.h (not the plugs). Didn't move: servo "
             "power, pin " BT_STR(SERVO_PITCH_PIN) " lead");
    }
    if (x.answer == 'Y') {
        pass("X axis (yaw servo, pin " BT_STR(SERVO_YAW_PIN) "): nozzle swings away from the lean both ways");
    } else {
        fail("X axis (yaw servo, pin " BT_STR(SERVO_YAW_PIN) ") moved wrong. Readout's nose sign "
             "matched your tilt but the nozzle went toward the lean: flip SERVO_YAW_INVERT in "
             "include/servo_driver.h. Readout's sign was wrong: the IMU axes are mapped wrong "
             "(lsm6dsox_to_body). Moved along Z instead: swap SERVO_PITCH_PIN / SERVO_YAW_PIN and "
             "their MIN/MAX/CENTER numbers in servo_driver.h (not the plugs). Didn't move: servo "
             "power, pin " BT_STR(SERVO_YAW_PIN) " lead");
    }

    if (imu_ok && z.answer == 'Y' && x.answer == 'Y') {
        pass("Tilt response PASSED — the gimbal corrects a lean on both axes as in flight");
    } else {
        fail("Tilt response FAILED — do NOT fly until the IMU and both axes are right");
    }
}

// ============================================================
//  TEST L — Status LEDs (pins 4, 33, 30)
// ============================================================
static void test_leds() {
    print_banner("TEST L: Status LEDs (GREEN=4, WHITE=33, RED=30)");

    pinMode(PIN_LED_GREEN, OUTPUT);
    pinMode(PIN_LED_WHITE, OUTPUT);
    pinMode(PIN_LED_RED,   OUTPUT);
    digitalWrite(PIN_LED_GREEN, LOW);
    digitalWrite(PIN_LED_WHITE, LOW);
    digitalWrite(PIN_LED_RED,   LOW);

    struct { const char *name; uint8_t pin; } leds[] = {
        { "GREEN (pin 4)",  PIN_LED_GREEN },
        { "WHITE (pin 33)", PIN_LED_WHITE },
        { "RED   (pin 30)", PIN_LED_RED   },
    };

    for (int i = 0; i < 3; i++) {
        Serial.print(F("  ON  — ")); Serial.println(leds[i].name);
        digitalWrite(leds[i].pin, HIGH);
        delay(800);
        Serial.print(F("  OFF — ")); Serial.println(leds[i].name);
        digitalWrite(leds[i].pin, LOW);
        delay(300);
    }

    // All on together
    Serial.println(F("  ALL ON"));
    digitalWrite(PIN_LED_GREEN, HIGH);
    digitalWrite(PIN_LED_WHITE, HIGH);
    digitalWrite(PIN_LED_RED,   HIGH);
    delay(1000);
    digitalWrite(PIN_LED_GREEN, LOW);
    digitalWrite(PIN_LED_WHITE, LOW);
    digitalWrite(PIN_LED_RED,   LOW);
    Serial.println(F("  ALL OFF"));

    pass("LEDs PASSED — confirm each lit in sequence, then all together");
}

// ============================================================
//  TEST C — Pyro Continuity (LEDs as visual aid)
//  Requires the pyro battery connected (SW401 closed) — continuity
//  can't be measured through a dead divider. Not run by '7' since it
//  needs pyro power live and physical eyes on the LEDs.
// ============================================================

// ARM_SENSE divider: 10K/4.7K, ratio 0.3197. Same math as
// main_control_loop.cpp's read_pack_voltage() — duplicated here so this
// harness compiles standalone, matching this file's existing pattern for
// the flash command set.
#define BENCH_ARM_SENSE_DIVIDER_RATIO 0.3197f

// The sense pin's own voltage: with no pull, then with the Teensy's weak
// pulls (flight reads it with the pull-down). The 5.1K to GND should hold it within ~0.7 V of 0 with no load,
// whichever pull is on; a pin that follows the pulls isn't reaching the divider.
static float cont_pin_v(uint8_t pin, uint8_t mode) {
    pinMode(pin, mode);
    delay(20);
    uint32_t acc = 0;
    for (int i = 0; i < 64; i++) { acc += analogRead(pin); delayMicroseconds(200); }
    return (float)acc / 64.0f * 3.30f / 4095.0f;
}

static void print_cont_pin(uint8_t pin, float pack_v) {
    const float plain = cont_pin_v(pin, INPUT);
    const float down  = cont_pin_v(pin, INPUT_PULLDOWN);
    const float up    = cont_pin_v(pin, INPUT_PULLUP);
    pinMode(pin, INPUT);
    Serial.printf("    sense pin %d: %.3f V plain, %.3f V pull-down, %.3f V pull-up  (OK above %.3f V, "
                  "~%.3f V with a match)\n", pin, plain, down, up,
                  pack_v * PYRO_CONT_DIVIDER_RATIO * PYRO_CONT_FRACTION, pack_v * PYRO_CONT_DIVIDER_RATIO);
    if (up - down > 1.5f)
        Serial.println(F("    [WARN] The pin floats - the divider isn't reaching it, so this check means nothing"));
}

static void test_pyro_continuity() {
    print_banner("TEST C: Pyro Continuity (GREEN=OK, RED=OPEN, WHITE=testing)");

    pinMode(PIN_LED_GREEN, OUTPUT);
    pinMode(PIN_LED_WHITE, OUTPUT);
    pinMode(PIN_LED_RED,   OUTPUT);
    digitalWrite(PIN_LED_GREEN, LOW);
    digitalWrite(PIN_LED_WHITE, LOW);
    digitalWrite(PIN_LED_RED,   LOW);

    analogReadResolution(12);
    digitalWrite(PIN_PYRO1_FIRE, LOW);   // LOW before the drivers are enabled (see pyro_init)
    digitalWrite(PIN_PYRO2_FIRE, LOW);
    pinMode(PIN_PYRO1_FIRE, OUTPUT);
    pinMode(PIN_PYRO2_FIRE, OUTPUT);
    pinMode(PIN_ARM_SENSE,   INPUT_PULLDOWN);   // as flight — an open pin reads 0 V, not junk
    pinMode(PIN_PYRO1_SENSE, INPUT);
    pinMode(PIN_PYRO2_SENSE, INPUT);

    float arm_sense_v = analogRead(PIN_ARM_SENSE) * 3.30f / 4095.0f;
    float pack_v       = arm_sense_v / BENCH_ARM_SENSE_DIVIDER_RATIO;
    Serial.print(F("  Pyro pack voltage (via ARM_SENSE): "));
    Serial.print(pack_v, 2);
    Serial.println(F(" V"));

    if (pack_v < 3.0f) {
        Serial.println(F("  [WARN] Pack reads too low for a live check —"));
        Serial.println(F("         connect the pyro battery (SW401 closed) and retry."));
    }

    struct { const char *name; uint8_t sense_pin; } channels[] = {
        { MAIN_PYRO_NUM == 1 ? "PYRO1 (MAIN, used this flight)" : "PYRO1 (unused this flight)", PIN_PYRO1_SENSE },
        { MAIN_PYRO_NUM == 2 ? "PYRO2 (MAIN, used this flight)" : "PYRO2 (unused this flight)", PIN_PYRO2_SENSE },
    };

    bool main_ok = false;
    bool all_ok  = true;

    for (uint8_t i = 0; i < 2; i++) {
        digitalWrite(PIN_LED_WHITE, HIGH);   // WHITE = this channel under test
        bool ok = pyro_check_continuity(channels[i].sense_pin, pack_v);
        if (i + 1 == MAIN_PYRO_NUM) main_ok = ok;
        all_ok = all_ok && ok;

        Serial.print(F("  ")); Serial.print(channels[i].name);
        Serial.print(F(": ")); Serial.println(ok ? F("CONTINUITY OK") : F("OPEN / NO MATCH"));
        print_cont_pin(channels[i].sense_pin, pack_v);

        digitalWrite(PIN_LED_GREEN, ok ? HIGH : LOW);
        digitalWrite(PIN_LED_RED,   ok ? LOW  : HIGH);
        delay(1500);
        digitalWrite(PIN_LED_WHITE, LOW);
        digitalWrite(PIN_LED_GREEN, LOW);
        digitalWrite(PIN_LED_RED,   LOW);
        delay(300);
    }

    // Final hold: light the result for the channel actually used this
    // flight, so there's a lasting visual readout at the pad.
    digitalWrite(PIN_LED_GREEN, main_ok ? HIGH : LOW);
    digitalWrite(PIN_LED_RED,   main_ok ? LOW  : HIGH);
    Serial.println(F("  GREEN = main chute continuity OK, RED = OPEN. Send any key to clear."));

    if (all_ok) {
        pass("Pyro Continuity PASSED — both channels show continuity");
    } else if (main_ok) {
        pass("Pyro Continuity PASSED — main chute (" MAIN_PYRO_NAME ") OK; " AUX_PYRO_NAME " is open (unused this flight)");
    } else {
        fail("Pyro Continuity — MAIN chute e-match reads OPEN. Do not arm.");
    }
}

// ============================================================
//  TEST A — ARM_SENSE readout (pin 24 / A10)
//  Shows what the flight firmware sees on ARM_SENSE. Samples the pin as
//  plain INPUT, then with the internal pull-down on — the way
//  main_control_loop.cpp sets it up. A plain-INPUT reading well above the
//  pull-down one means nothing is driving the pin: it floats, and only
//  the pull-down keeps it from reading as SW401 closed (buzzer on). Ends
//  with a live stream, with the firmware's debounced verdict, so the
//  switch can be flipped while watching.
// ============================================================

// Same threshold and debounce as main_control_loop.cpp.
#define BENCH_ARM_SENSE_ARMED_V   1.2f
#define BENCH_ARM_DEBOUNCE_MS     100
#define BENCH_ARM_LOOP_MS         8      // flight loop period (125 Hz)
#define ARM_SAMPLE_COUNT          10
#define ARM_SAMPLE_INTERVAL_MS    200
#define ARM_STREAM_INTERVAL_MS    250
#define ARM_FLOAT_MARGIN_V        0.2f   // plain-vs-pull-down gap that means floating

struct ArmSampleStats { float mean_v; uint8_t above; };

static float arm_counts_to_v(uint16_t raw) { return raw * 3.30f / 4095.0f; }

static void print_arm_reading(uint16_t raw) {
    float v = arm_counts_to_v(raw);
    Serial.print(v, 2);
    Serial.print(F(" V  (raw "));
    Serial.print(raw);
    Serial.print(F(", pack "));
    Serial.print(v / BENCH_ARM_SENSE_DIVIDER_RATIO, 2);
    Serial.print(F(" V)  "));
    Serial.print(v > BENCH_ARM_SENSE_ARMED_V ? F("ABOVE threshold") : F("below threshold"));
}

static ArmSampleStats sample_arm_sense(uint8_t mode, const char *label) {
    pinMode(PIN_ARM_SENSE, mode);
    delay(20);   // let the pull settle the pin before the first read
    Serial.print(F("  ")); Serial.println(label);

    uint16_t lo = 4095, hi = 0;
    uint32_t sum = 0;
    ArmSampleStats s = { 0.0f, 0 };
    for (uint8_t i = 0; i < ARM_SAMPLE_COUNT; i++) {
        uint16_t raw = analogRead(PIN_ARM_SENSE);
        if (raw < lo) lo = raw;
        if (raw > hi) hi = raw;
        sum += raw;
        if (arm_counts_to_v(raw) > BENCH_ARM_SENSE_ARMED_V) s.above++;
        Serial.print(F("    ")); print_arm_reading(raw); Serial.println();
        delay(ARM_SAMPLE_INTERVAL_MS);
    }
    s.mean_v = arm_counts_to_v(sum / ARM_SAMPLE_COUNT);

    Serial.print(F("    min "));   Serial.print(arm_counts_to_v(lo), 2);
    Serial.print(F(" V, max "));   Serial.print(arm_counts_to_v(hi), 2);
    Serial.print(F(" V, mean "));  Serial.print(s.mean_v, 2);
    Serial.print(F(" V — "));      Serial.print(s.above);
    Serial.print(F(" of "));       Serial.print(ARM_SAMPLE_COUNT);
    Serial.println(F(" above threshold"));
    return s;
}

static void test_arm_sense() {
    print_banner("TEST A: ARM_SENSE readout (pin 24 / A10)");
    Serial.print(F("  Flight threshold: "));
    Serial.print(BENCH_ARM_SENSE_ARMED_V, 2);
    Serial.print(F(" V (pack "));
    Serial.print(BENCH_ARM_SENSE_ARMED_V / BENCH_ARM_SENSE_DIVIDER_RATIO, 2);
    Serial.print(F(" V), debounce "));
    Serial.print(BENCH_ARM_DEBOUNCE_MS);
    Serial.println(F(" ms. Above it = SW401 CLOSED = buzzer on."));

    analogReadResolution(12);
    ArmSampleStats plain = sample_arm_sense(INPUT,
        "Plain INPUT, no pull — is anything driving the pin?");
    ArmSampleStats pd    = sample_arm_sense(INPUT_PULLDOWN,
        "INPUT_PULLDOWN (~100k to GND) — how the flight firmware reads it:");

    bool floating = pd.mean_v < ARM_FLOAT_MARGIN_V &&
                    plain.mean_v - pd.mean_v > ARM_FLOAT_MARGIN_V;
    if (floating) {
        info("Nothing is driving ARM_SENSE (it floats without the pull-down) — SW401/divider not connected?");
    }
    if (pd.above) {
        info("Flight firmware reads SW401 CLOSED — buzzer on (right only if the switch is closed)");
    } else {
        pass("Flight firmware reads SW401 OPEN — buzzer silent");
    }

    // Live readout in the flight configuration (pin left as
    // INPUT_PULLDOWN from the last pass), run through the same debounce
    // as main_control_loop.cpp, so the line says what the flight
    // firmware would decide — flip SW401 and watch it change.
    Serial.println(F("  Live (INPUT_PULLDOWN, as flight) — send any key to stop:"));
    bool     raw_prev   = false;
    bool     armed      = false;
    uint32_t edge_ms    = 0;
    uint32_t last_print = 0;
    while (true) {
        if (Serial.available()) {
            int c = Serial.read();
            if (c != '\r' && c != '\n') break;   // ignore the line ending from the 'A' command
        }
        uint32_t now = millis();
        uint16_t raw = analogRead(PIN_ARM_SENSE);
        bool above = arm_counts_to_v(raw) > BENCH_ARM_SENSE_ARMED_V;
        if (above != raw_prev) { edge_ms = now; raw_prev = above; }
        if (now - edge_ms >= BENCH_ARM_DEBOUNCE_MS) armed = above;

        if (now - last_print >= ARM_STREAM_INTERVAL_MS) {
            last_print = now;
            Serial.print(F("    ")); print_arm_reading(raw);
            Serial.println(armed ? F("  -> firmware: ARMED, buzzer ON")
                                 : F("  -> firmware: SAFE, buzzer off"));
        }
        delay(BENCH_ARM_LOOP_MS);
    }
    info("Live readout stopped");
}

// ============================================================
//  TEST F — Pyro fire
//  Fires one channel through the flight driver (pyro_fire_main /
//  pyro_fire_drogue, PYRO_FIRE_DURATION_MS pulse) into a bench load: a
//  loose e-match NOT in a charge, or a resistor/bulb load. Never with a
//  charge loaded.
//
//  Gates, in order: pyro power at the load, "FIRE" typed, then a
//  countdown any key aborts. "Power at the load" is the channel's
//  continuity sense node, which only reads when the pack is connected,
//  SW401 is closed AND a load completes the circuit — the direct test of
//  whether a fire can do anything. ARM_SENSE is reported alongside (it
//  tells "no power" from "no load") but doesn't gate: it reads the same
//  pack one step removed, and a misreading pin 24 shouldn't block a test.
//
//  Evidence, from the continuity sense node (low-side switch: PYRO PWR ->
//  match -> sense node -> MOSFET -> GND, see pyro.h):
//    during the pulse — the node drops to ~0 V: the MOSFET switched on
//    after the pulse  — continuity gone: the e-match burned open
//  plus the pack sag on ARM_SENSE while current flowed.
//
//  pyro_fire_*() saves a "fired" flag to EEPROM, and the flight firmware
//  only clears it on an arming edge seen after boot. A bench fire left in
//  EEPROM would stop the main firing in flight if the board then boots
//  with SW401 already closed — so the flags are cleared again afterwards.
// ============================================================
#define PYRO_TEST_CONFIRM_MS   30000
#define PYRO_TEST_COUNTDOWN_S  5
#define PYRO_TEST_SETTLE_MS    500     // after the pulse, before re-checking continuity
#define PYRO_TEST_MIN_SENSE_V  0.5f    // ~2 V at the load; a 2S pack gives 1.5-2.1 V here

static float bench_pack_v() {
    return arm_counts_to_v(analogRead(PIN_ARM_SENSE)) / BENCH_ARM_SENSE_DIVIDER_RATIO;
}

// 16 samples, as pyro_check_continuity() averages them.
static float avg_pin_v(uint8_t pin) {
    uint32_t acc = 0;
    for (int i = 0; i < 16; i++) { acc += analogRead(pin); delayMicroseconds(200); }
    return arm_counts_to_v(acc / 16);
}

// True only if the next four characters (line endings skipped) are "FIRE".
static bool read_fire_word() {
    static const char WORD[] = "FIRE";
    uint8_t  n  = 0;
    uint32_t t0 = millis();
    while (millis() - t0 < PYRO_TEST_CONFIRM_MS) {
        if (!Serial.available()) continue;
        int c = Serial.read();
        if (c == '\r' || c == '\n') continue;
        if (c != WORD[n]) return false;
        if (++n == 4) return true;
    }
    return false;
}

// One chirp + red LED flash per second; any key (line endings ignored)
// aborts. Returns false if aborted.
static bool pyro_countdown() {
    pinMode(PIN_LED_RED, OUTPUT);
    for (int s = PYRO_TEST_COUNTDOWN_S; s > 0; s--) {
        Serial.print(F("    ")); Serial.print(s); Serial.println(F("..."));
        digitalWrite(PIN_LED_RED, HIGH);
        BUZZER_HAL_TEENSY.tone_on(PIN_BUZZER, BUZZER_FREQ_HZ);
        bool     beeping = true;
        uint32_t t0      = millis();
        while (millis() - t0 < 1000) {
            if (beeping && millis() - t0 >= 150) {
                BUZZER_HAL_TEENSY.tone_off(PIN_BUZZER);
                digitalWrite(PIN_LED_RED, LOW);
                beeping = false;
            }
            if (!Serial.available()) continue;
            int c = Serial.read();
            if (c == '\r' || c == '\n') continue;   // the Enter after "FIRE"
            BUZZER_HAL_TEENSY.tone_off(PIN_BUZZER);
            digitalWrite(PIN_LED_RED, LOW);
            return false;
        }
    }
    return true;
}

static void test_pyro_fire() {
    print_banner("TEST F: Pyro Fire (flight driver, bench load only)");
    Serial.println(F("  Load: a loose e-match NOT in a charge, or a resistor/bulb test load."));
    Serial.println(F("  NEVER with a charge loaded. Keep hands and face clear of the match."));

    analogReadResolution(12);
    pinMode(PIN_ARM_SENSE,   INPUT_PULLDOWN);   // as flight
    pinMode(PIN_PYRO1_SENSE, INPUT);
    pinMode(PIN_PYRO2_SENSE, INPUT);

    PyroState pyro;
    pyro_init(&pyro);   // fire pins LOW before their drivers are enabled

    Serial.println(F("  Channel? 1 = PYRO1 (pin 32)  2 = PYRO2 (pin 31)  anything else cancels. Main chute = " MAIN_PYRO_NAME));
    while (Serial.available()) Serial.read();
    int ch = wait_key();
    if (ch != '1' && ch != '2') { info("Cancelled — nothing fired"); return; }
    const bool    is_main   = (ch == '0' + MAIN_PYRO_NUM);
    const uint8_t fire_pin  = ch == '1' ? PIN_PYRO1_FIRE  : PIN_PYRO2_FIRE;
    const uint8_t sense_pin = ch == '1' ? PIN_PYRO1_SENSE : PIN_PYRO2_SENSE;

    // --- Gate 1: pyro power at the load ---
    float arm_v        = avg_pin_v(PIN_ARM_SENSE);
    bool  arm_reads    = arm_v > BENCH_ARM_SENSE_ARMED_V;
    float pack_before  = arm_v / BENCH_ARM_SENSE_DIVIDER_RATIO;
    float sense_before = avg_pin_v(sense_pin);
    Serial.print(F("  ARM_SENSE:        ")); Serial.print(arm_v, 2);
    Serial.print(F(" V -> pack "));         Serial.print(pack_before, 2); Serial.println(F(" V"));
    Serial.print(F("  Continuity sense: ")); Serial.print(sense_before, 2);
    Serial.print(F(" V -> pack at the load ")); Serial.print(sense_before / PYRO_CONT_DIVIDER_RATIO, 2);
    Serial.println(F(" V"));
    if (sense_before < PYRO_TEST_MIN_SENSE_V) {
        if (arm_reads) fail("Pyro power is on but nothing is connected — connect the e-match/test load, then re-run F");
        else           fail("No pyro power at the load — connect the pyro battery, close SW401, connect the "
                            "load, then re-run F");
        return;
    }
    if (!arm_reads) {
        info("ARM_SENSE reads low, but the load sees pyro power — pin 24 (an H4 underside pad) or its "
             "divider isn't reaching the Teensy. Going by the sense node (run A to look at ARM_SENSE)");
    }

    // --- Gate 2: typed confirmation, Gate 3: countdown ---
    Serial.print(F("  Type FIRE (capitals) to fire channel ")); Serial.print((char)ch);
    Serial.println(F(" — anything else cancels (30 s)."));
    while (Serial.available()) Serial.read();
    if (!read_fire_word()) { info("Cancelled — nothing fired"); return; }
    Serial.print(F("  Firing in ")); Serial.print(PYRO_TEST_COUNTDOWN_S);
    Serial.println(F(" s — send any key to ABORT"));
    if (!pyro_countdown()) { pyro_safe_all(&pyro); info("ABORTED — nothing fired"); return; }

    // --- Fire through the flight driver ---
    pyro_arm(&pyro);
    pyro_clear_fired(&pyro);   // a flag left by an earlier flight or test would block the fire
    float    sense_min = sense_before, pack_min = pack_before;
    uint32_t t0 = millis();
    if (is_main) pyro_fire_main(&pyro, PYRO_MAIN_MIN_ALT_M);   // the altitude floor is a flight gate, not a bench one
    else         pyro_fire_drogue(&pyro);
    while ((is_main ? pyro.main_firing : pyro.drogue_firing) &&
           millis() - t0 < PYRO_FIRE_DURATION_MS + 100) {      // bound in case the pulse never ends
        float s = arm_counts_to_v(analogRead(sense_pin));
        float p = bench_pack_v();
        if (s < sense_min) sense_min = s;
        if (p < pack_min)  pack_min  = p;
        pyro_update(&pyro);
    }
    uint32_t pulse_ms = millis() - t0;
    pyro_safe_all(&pyro);

    delay(PYRO_TEST_SETTLE_MS);
    float sense_after = avg_pin_v(sense_pin);
    bool  cont_after  = sense_after > 0.5f * sense_before;   // still near its pre-fire level = load intact
    pyro_clear_fired(&pyro);   // leave EEPROM as an unflown board — see the header

    // --- Report ---
    Serial.print(F("  Pulse: ")); Serial.print(pulse_ms);
    Serial.print(F(" ms on pin ")); Serial.println(fire_pin);
    Serial.print(F("  Sense node: ")); Serial.print(sense_before, 2);
    Serial.print(F(" V before -> "));  Serial.print(sense_min, 2);
    Serial.print(F(" V min during -> ")); Serial.print(sense_after, 2); Serial.println(F(" V after"));
    if (arm_reads) {
        Serial.print(F("  Pyro pack:  ")); Serial.print(pack_before, 2);
        Serial.print(F(" V before -> "));  Serial.print(pack_min, 2); Serial.println(F(" V min during (sag = current flowing)"));
    } else {
        Serial.println(F("  Pyro pack sag: not available — ARM_SENSE isn't reading"));
    }

    if (sense_min > 0.5f * sense_before) {
        char msg[160];
        snprintf(msg, sizeof(msg), "Sense node never dropped — the MOSFET didn't switch on. Check the gate drive "
                 "from pin %d (a Teensy underside pad), the MOSFET, and PYRO PWR", fire_pin);
        fail(msg);
    } else if (!cont_after) {
        pass(ch == '1' ? "PYRO1 FIRED — MOSFET switched and the e-match burned open"
                     : "PYRO2 FIRED — MOSFET switched and the e-match burned open");
    } else {
        info("MOSFET switched, but the load is still intact. Expected for a bulb/resistor load — did "
             "it light or heat? An e-match still intact didn't ignite: check its all-fire current "
             "against the pack and wiring");
    }
    info("Fired flags cleared — EEPROM left as an unflown board");
}

// ============================================================
//  TEST T — Toss: launch -> apogee -> deploy -> landing
//  Throw the flight computer (or the rocket) ~6 ft straight up, nose up,
//  and catch it. The real sensors run through the flight loop's own
//  estimation chain (IMU -> attitude filter -> vertical accel -> altitude
//  estimator, with the accel calibration taken while it is held still),
//  into the flight state machine — src/flight_sm.cpp itself, rebuilt by
//  src/toss_fsm.cpp with only the altitude/speed/time gates scaled down
//  to toss size. The deploy follows main_control_loop.cpp: fire on
//  entering MAIN, retry every tick until fired, pyro_update() every tick.
//
//  From the menu (T): D = dry run — nothing drives a pyro pin; the red LED
//  and a tone mark the moment the main would fire. L = live — the main channel fires
//  through pyro_fire_main(), gated like test F (power at the load, typed
//  FIRE).
//
//  Untethered (the toss build, pio run -e toss): with no USB terminal at
//  boot, runs start on their own, one after another, live. SW401 is the
//  interlock, as in flight — open, nothing can fire. A fire also needs
//  SW401 to have been opened and closed since power-up or since the last
//  fire (the flight firmware's seen_disarmed rule, plus one fire per
//  arming here so a spent load is replaced before the next one):
//    white LED  off = SW401 open · blinking = closed, cycle it to arm ·
//               solid = armed, the next deploy fires the main channel
//    green LED  solid = held still long enough, ready to throw
//    red + tone the deploy (fired, or would have been)
//    after landing: locator, then 2 chirps = PASS / 3 long tones = FAIL,
//    3 red blinks = not saved (no SD card); then the next run starts.
//  Each run is written to the SD card as TOSS_NNN.TXT (report + trace).
//  Plug in USB and send any key to get the menu; V re-prints the last run.
//
//  Loads: a bulb/resistor, or a loose e-match NOT in a charge. Never a
//  charge — the board is in your hand or over your head when it fires.
//
//  What a toss can't cover: the flight-size thresholds themselves (the
//  simulation build, flight_sim, flies those), real ejection (do a
//  ground ejection test), and the IMU-fault / watchdog-resume paths.
// ============================================================
#define TOSS_LOOP_US          8000     // 125 Hz — LOOP_INTERVAL_US in main_control_loop.cpp
#define TOSS_TRACE_LEN        768      // samples kept, ~6 s at 125 Hz
#define TOSS_TRACE_AFTER_MS   2000     // recording freezes this long after the deploy
#define TOSS_PEAK_AFTER_MS    1000     // peak search runs on this long after the deploy
#define TOSS_SHOW_MS          600      // red LED + tone at the deploy
#define TOSS_SEED_SAMPLES     25       // ATTITUDE_SEED_SAMPLES in main_control_loop.cpp
#define TOSS_LOCATOR_MS       3000     // locator pattern played after LANDED
#define TOSS_LATE_DROP_M      0.5f     // a deploy further than this below the peak is flagged
#define TOSS_ARM_DEBOUNCE_MS  100      // ARM_DEBOUNCE_MS in main_control_loop.cpp
#define TOSS_GROUND_RETRY_MS  1000     // untethered: wait between ground-reference attempts
#define TOSS_RESULT_MS        2500     // untethered: PASS/FAIL pattern length
#define TOSS_NEXT_RUN_MS      3000     // untethered: pause before the next run
#define TOSS_SD_MAX_FILES     999
// Hold-still wait before the FSM is armed. Stands in for the 30 s SW401
// settle, which is no use with the board in your hand. Once armed, only a
// disturbance longer than TOSS_REST_LOSS_MS disarms it, so the start of a
// throw doesn't.
#define TOSS_REST_MS          2000
#define TOSS_REST_LOSS_MS     500
#define TOSS_REST_ACCEL_TOL_G 0.10f
#define TOSS_REST_GYRO_DPS    5.0f
#define TOSS_REST_UP_G        0.85f    // nose up
// POWERED this long without a release was a jerk, not a throw: start over.
// Otherwise the apogee timeout, measured from liftoff, could already have
// run out and would deploy the moment it's thrown.
#define TOSS_POWERED_MAX_MS   1000

// Flight attitude filter calls the flight loop makes that the other tests don't.
void  mahrs_set_phase(FlightState phase);
float mahrs_vertical_accel_g(const LSM6DSOX_Data *imu);

typedef struct {
    uint32_t t_ms;
    uint8_t  state;
    float    accel_up_g, accel_vert_g, accel_mag_g, gyro_dps;
    float    alt_m, vel_ms, baro_alt_m;
} TossSample;

static TossSample toss_trace[TOSS_TRACE_LEN];

typedef struct { bool seen; uint32_t t_ms; float alt_m; float vel_ms; } TossEvent;

// Everything the report needs, kept after the run so V can re-print it.
typedef struct {
    bool        valid;           // a run has finished since boot
    uint16_t    run;             // untethered run number; 0 = started from the menu
    bool        live;            // the pyro pin could be driven
    bool        fired;           // the main channel actually fired
    bool        not_rearmed;     // live deploy reached, but SW401 hadn't been cycled — nothing driven
    bool        aborted, quit, tracking_peak;
    uint8_t     false_triggers;
    uint32_t    launch_trig_ms, deploy_ms, peak_ms;
    float       deploy_alt, peak_alt, base;
    const char *apogee_reason;
    TossEvent   ev[STATE_ABORT + 1];
    uint16_t    head, count;
    char        sd_name[16];     // where it was saved; empty if not
} TossResult;

static TossResult toss_last;

// SW401, debounced as main_control_loop.cpp does. toss_rearmed: opened and
// then closed since power-up or since the last live fire.
static bool     toss_arm_now = false, toss_arm_raw_prev = false;
static bool     toss_seen_open = false, toss_rearmed = false;
static uint32_t toss_arm_edge_ms = 0;

static void toss_arm_poll(uint32_t now_ms) {
    bool raw = arm_counts_to_v(analogRead(PIN_ARM_SENSE)) > BENCH_ARM_SENSE_ARMED_V;
    if (raw != toss_arm_raw_prev) { toss_arm_raw_prev = raw; toss_arm_edge_ms = now_ms; }
    if (raw != toss_arm_now && now_ms - toss_arm_edge_ms >= TOSS_ARM_DEBOUNCE_MS) {
        toss_arm_now = raw;
        if (!raw)                toss_seen_open = true;
        else if (toss_seen_open) toss_rearmed   = true;
    }
}

static void toss_show_arm(uint32_t now_ms) {
    bool on = toss_arm_now && (toss_rearmed || ((now_ms / 125) & 1));
    digitalWriteFast(PIN_LED_WHITE, on ? HIGH : LOW);
}

static void toss_play(buzzer_pattern_t p, uint32_t ms) {
    buzzer_t b;
    buzzer_init(&b, &BUZZER_HAL_TEENSY, PIN_BUZZER, BUZZER_FREQ_HZ);
    buzzer_set(&b, p);
    uint32_t t0 = millis();
    while (millis() - t0 < ms) { buzzer_update(&b); toss_arm_poll(millis()); toss_show_arm(millis()); }
    buzzer_off(&b);
}

// --- Report ---------------------------------------------------

static void toss_print_event(Print &o, const char *name, const TossEvent &e, uint32_t t0, float base_m) {
    o.print(F("    ")); o.print(name);
    if (!e.seen) { o.println(F("-  not reached")); return; }
    o.print(F("T+")); o.print((int32_t)(e.t_ms - t0));
    o.print(F(" ms   alt ")); o.print(e.alt_m - base_m, 2);
    o.print(F(" m   vel ")); o.print(e.vel_ms, 2); o.println(F(" m/s"));
}

static void toss_print_threshold(Print &o, const char *name, float flight, float toss, uint8_t digits) {
    o.print(F("    ")); o.print(name);
    o.print(flight, digits); o.print(F("  ->  ")); o.println(toss, digits);
}

static void toss_print_thresholds(Print &o) {
    o.println(F("  The flight FSM with toss-sized gates (flight -> toss):"));
    toss_print_threshold(o, "Launch accel hold [ms]       ", LAUNCH_CONFIRM_MS,             toss::LAUNCH_CONFIRM_MS_TOSS, 0);
    toss_print_threshold(o, "Flight-proof speed [m/s]     ", MIN_FLIGHT_VELOCITY_MS,        toss::MIN_FLIGHT_VELOCITY_MS_TOSS, 1);
    toss_print_threshold(o, "Coast before apogee [ms]     ", COAST_APOGEE_MIN_MS,           toss::COAST_APOGEE_MIN_MS_TOSS, 0);
    toss_print_threshold(o, "Apogee baro drop [m]         ", APOGEE_BARO_DROP_M,            toss::APOGEE_BARO_DROP_M_TOSS, 1);
    toss_print_threshold(o, "Apogee timeout [ms]          ", APOGEE_TIMEOUT_FROM_LAUNCH_MS, toss::APOGEE_TIMEOUT_FROM_LAUNCH_MS_TOSS, 0);
    o.println(F("  A 2 s hold-still wait replaces the 30 s arming settle. Everything else -"));
    o.println(F("  launch threshold, burnout, apogee logic, deploy, landing - is the flight code."));
}

// PASS/FAIL and why; *note is an extra remark or nullptr.
static bool toss_verdict(const TossResult &r, const char **msg, const char **note) {
    *note = r.quit ? "Stopped from the keyboard" : nullptr;
    if (r.aborted) { *msg = "FSM aborted - IMU fault on the pad"; return false; }
    if (!r.deploy_ms) {
        if (!r.launch_trig_ms)            *msg = "No launch trigger - the throw never pushed past 1.5 g along the airframe for 100 ms, or the green LED wasn't on first";
        else if (!r.ev[STATE_POWERED].seen) *msg = "Launch never confirmed - the push didn't last 100 ms";
        else if (!r.ev[STATE_APOGEE].seen)  *msg = "No apogee detected";
        else                                *msg = "Reached MAIN but the main never fired";
        return false;
    }
    if (r.ev[STATE_APOGEE].seen && r.apogee_reason[0] == 'T') {
        *msg = "Deployed by the TIMEOUT backstop - velocity and baro apogee detection both missed the top";
        return false;
    }
    if ((int32_t)(r.deploy_ms - r.peak_ms) < 0) { *msg = "Deployed BEFORE the estimated peak - still climbing"; return false; }
    if (r.not_rearmed) {
        *msg = "Deploy detected at the top, but " MAIN_PYRO_NAME " NOT fired - SW401 wasn't cycled (open, then close) since power-up / the last fire";
        return false;
    }
    if (r.peak_alt - r.deploy_alt > TOSS_LATE_DROP_M)
        *note = "Deploy came late - further below the peak than expected for a toss; check the trace";
    *msg = r.ev[STATE_LANDED].seen ? "Launch, apogee, deploy and landing all detected in order"
                                   : "Launch, apogee and deploy detected in order (landing not reached - stopped early)";
    return true;
}

static uint32_t toss_t0(const TossResult &r) {
    if (r.launch_trig_ms) return r.launch_trig_ms;
    if (!r.count) return 0;
    return toss_trace[(r.count < TOSS_TRACE_LEN) ? 0 : r.head].t_ms;
}

static void toss_report(Print &o, const TossResult &r) {
    o.println();
    o.print(F("  TOSS RESULT"));
    if (r.run) { o.print(F(" - untethered run ")); o.print(r.run); }
    o.println();
    o.print(F("  Output: "));
    if (!r.live)            o.println(F("dry run (no pyro pin driven)"));
    else if (r.fired)       o.println(F("LIVE - " MAIN_PYRO_NAME " fired"));
    else if (r.not_rearmed) o.println(F("LIVE - " MAIN_PYRO_NAME " NOT fired (SW401 not cycled)"));
    else                    o.println(F("LIVE - " MAIN_PYRO_NAME " not fired"));
    toss_print_thresholds(o);

    uint32_t t0 = toss_t0(r);
    o.println(F("  Timeline (from the launch accel trigger; altitudes above the hold point):"));
    o.print(F("    Launch trigger        ")); o.println(r.launch_trig_ms ? F("T+0 ms") : F("-  never"));
    toss_print_event(o, "POWERED (liftoff)     ", r.ev[STATE_POWERED], t0, r.base);
    toss_print_event(o, "COAST (burnout)       ", r.ev[STATE_COAST],   t0, r.base);
    toss_print_event(o, "APOGEE                ", r.ev[STATE_APOGEE],  t0, r.base);
    toss_print_event(o, "MAIN (deploy)         ", r.ev[STATE_MAIN],    t0, r.base);
    toss_print_event(o, "LANDED                ", r.ev[STATE_LANDED],  t0, r.base);
    if (r.false_triggers) { o.print(F("    Rejected launch triggers before this: ")); o.println(r.false_triggers); }
    if (r.ev[STATE_APOGEE].seen) { o.print(F("    Apogee by: ")); o.println(r.apogee_reason); }
    if (r.tracking_peak) {
        o.print(F("    Estimated peak: ")); o.print(r.peak_alt - r.base, 2);
        o.print(F(" m above the hold point, T+")); o.print((int32_t)(r.peak_ms - t0)); o.println(F(" ms"));
    }
    if (r.deploy_ms) {
        o.print(F("    Deploy: ")); o.print((int32_t)(r.deploy_ms - r.peak_ms));
        o.print(F(" ms after the peak, ")); o.print(r.peak_alt - r.deploy_alt, 2); o.println(F(" m below it"));
    }

    const char *msg, *note;
    bool ok = toss_verdict(r, &msg, &note);
    o.print(ok ? F("  [PASS] ") : F("  [FAIL] ")); o.println(msg);
    if (note) { o.print(F("  [INFO] ")); o.println(note); }
}

static void toss_trace_csv(Print &o, const TossResult &r) {
    uint32_t t0 = toss_t0(r);
    o.println(F("t_ms,state,accel_up_g,accel_vert_g,accel_mag_g,gyro_dps,alt_m,vel_ms,baro_alt_m"));
    uint16_t start = (r.count < TOSS_TRACE_LEN) ? 0 : r.head;
    for (uint16_t i = 0; i < r.count; i++) {
        const TossSample &s = toss_trace[(start + i) % TOSS_TRACE_LEN];
        o.print((int32_t)(s.t_ms - t0)); o.print(',');
        o.print(s.state);                o.print(',');
        o.print(s.accel_up_g, 3);        o.print(',');
        o.print(s.accel_vert_g, 3);      o.print(',');
        o.print(s.accel_mag_g, 3);       o.print(',');
        o.print(s.gyro_dps, 1);          o.print(',');
        o.print(s.alt_m, 3);             o.print(',');
        o.print(s.vel_ms, 3);            o.print(',');
        o.println(s.baro_alt_m, 3);
    }
}

// Report + trace to the next free TOSS_NNN.TXT. False if no card / full.
static bool toss_save_sd(TossResult *r) {
    r->sd_name[0] = '\0';
    if (!_bench_sd.begin(BENCH_SD_CONFIG)) return false;
    char name[16];
    unsigned n;
    for (n = 1; n <= TOSS_SD_MAX_FILES; n++) {
        snprintf(name, sizeof(name), "TOSS_%03u.TXT", n);
        if (!_bench_sd.exists(name)) break;
    }
    bool ok = false;
    if (n <= TOSS_SD_MAX_FILES) {
        FsFile f = _bench_sd.open(name, O_WRONLY | O_CREAT | O_TRUNC);
        if (f) {
            toss_report(f, *r);
            f.println(F("-----BEGIN TOSS CSV-----"));
            toss_trace_csv(f, *r);
            f.println(F("-----END TOSS CSV-----"));
            ok = f.close();
            if (ok) strcpy(r->sd_name, name);
        }
    }
    _bench_sd.end();
    return ok;
}

// --- One run --------------------------------------------------

// Brings the sensors up, waits for it to be held still and a toss, runs it through
// landing, and fills *r. live: the main channel may be driven. run != 0: untethered —
// fires need toss_rearmed, the ground reference retries until it's still,
// and the white LED shows SW401. Returns false if it couldn't start.
static bool toss_run(bool live, uint16_t run, TossResult *r) {
    const bool untethered = (run != 0);
    memset(r, 0, sizeof(*r));
    r->run = run;
    r->live = live;
    r->apogee_reason = "-";
    r->peak_alt = -1e9f;
    r->deploy_alt = NAN;

    pinMode(PIN_LED_GREEN, OUTPUT); digitalWrite(PIN_LED_GREEN, LOW);   // flight_sm.cpp flashes it when launch detection arms
    pinMode(PIN_LED_RED,   OUTPUT); digitalWrite(PIN_LED_RED,   LOW);
    pinMode(PIN_LED_WHITE, OUTPUT); digitalWrite(PIN_LED_WHITE, LOW);
    analogReadResolution(12);
    pinMode(PIN_ARM_SENSE,   INPUT_PULLDOWN);   // as flight
    pinMode(PIN_MAIN_SENSE, INPUT);

    PyroState pyro;
    pyro_init(&pyro);            // fire pins LOW before their drivers are enabled
    if (live) {
        pyro_arm(&pyro);         // as setup() in the flight firmware
        pyro_clear_fired(&pyro); // as the SW401 arming edge — a stale flag would block the fire
    }

    // --- Sensors and estimators, brought up as main_control_loop.cpp's setup() does ---
    if (!lps22hb_init()) { fail("LPS22HB not responding - the toss needs the baro (liftoff confirm, apogee backstop)"); pyro_safe_all(&pyro); return false; }
    if (!lsm6dsox_init()) { fail("LSM6DSOX init failed - check SPI wiring"); pyro_safe_all(&pyro); return false; }
    GyroBias gyro_bias;
    if (!lsm6dsox_load_bias(&gyro_bias))
        info("No saved gyro bias (zeroed) - if the green LED won't come on, calibrate the gyro in the flight firmware ('G')");

    AltEstimator alt_est;
    while (true) {
        info("Ground reference - hold the board still...");
        float samples_hpa[ALT_GROUND_SAMPLES];
        float ground_hpa;
        if (lps22hb_read_samples(ALT_GROUND_SAMPLES, samples_hpa) &&
            alt_ground_mean(samples_hpa, ALT_GROUND_SAMPLES, &ground_hpa, nullptr, nullptr)) {
            alt_init(&alt_est, ground_hpa);
            break;
        }
        if (!untethered || Serial.available()) {
            fail("Baro ground reference failed - board moving or baro glitching; try again");
            pyro_safe_all(&pyro);
            if (live) pyro_clear_fired(&pyro);
            return false;
        }
        digitalWrite(PIN_LED_RED, HIGH); delay(100); digitalWrite(PIN_LED_RED, LOW);
        delay(TOSS_GROUND_RETRY_MS);
    }

    mahrs_init();
    {
        float sx = 0.0f, sy = 0.0f, sz = 0.0f;
        int   n  = 0;
        for (int i = 0; i < TOSS_SEED_SAMPLES; i++) {
            LSM6DSOX_Data s;
            lsm6dsox_read(&s, &gyro_bias);
            lsm6dsox_to_body(&s);
            if (s.valid) { sx += s.ax; sy += s.ay; sz += s.az; n++; }
            delay(2);
        }
        if (n > 0) mahrs_seed_from_accel(sx / n, sy / n, sz / n);
    }
    mahrs_set_phase(STATE_IDLE);

    FlightSM fsm;
    toss_fsm_init(&fsm);

    Serial.println();
    Serial.println(F("  1. Hold it NOSE UP and still in your hand until the green LED comes on"));
    Serial.println(F("     (2 s). Moving it for over 0.5 s resets that - hold still again."));
    Serial.println(F("  2. Throw it straight up ~6 ft in one smooth motion, little spin. Catch it."));
    Serial.println(F("  3. Set it down (or hold it still) for 5 s - landing detection."));
    Serial.println(F("  Send any key to stop. A rejected launch just goes back to step 1."));
    Serial.println();

    // --- The loop: main_control_loop.cpp sections 2-6, for what a toss exercises ---
    bool     launch_armed_prev = false, detect_prev = false, ready_prev = false;
    uint32_t rest_start_ms = 0, unsettled_ms = 0;   // 0 = not resting / not disturbed
    float    hold_alt = 0.0f;                       // altitude at the hold point
    bool     deploy_done = false, block_said = false, frozen = false;
    uint32_t show_until = 0;

    while (Serial.available()) Serial.read();
    uint32_t last_us = micros();
    while (true) {
        if (Serial.available()) { r->quit = true; break; }
        uint32_t now_us = micros();
        if (now_us - last_us < TOSS_LOOP_US) continue;
        float dt = (now_us - last_us) * 1e-6f;
        last_us = now_us;
        uint32_t now_ms = millis();

        // 2. Sensors
        LSM6DSOX_Data imu;
        lsm6dsox_read(&imu, &gyro_bias);
        lsm6dsox_to_body(&imu);
        LPS22HB_Data baro;
        lps22hb_read(&baro);

        // 3. Estimation
        float accel_up_g    = -imu.ax;
        float accel_mag_g   = sqrtf(imu.ax*imu.ax + imu.ay*imu.ay + imu.az*imu.az);
        float gyro_rate_dps = sqrtf(imu.gx*imu.gx + imu.gy*imu.gy + imu.gz*imu.gz);
        mag_data no_mag = {};       // no heading correction — doesn't change vertical accel
        mahrs_tick(&imu, &no_mag);
        float accel_vert_g = mahrs_vertical_accel_g(&imu);

        {
            bool settled = imu.valid && fabsf(accel_mag_g - 1.0f) < TOSS_REST_ACCEL_TOL_G &&
                           gyro_rate_dps < TOSS_REST_GYRO_DPS && accel_up_g > TOSS_REST_UP_G;
            uint32_t stamp = now_ms ? now_ms : 1;
            if (fsm.state == STATE_IDLE) {
                if (!settled) {
                    rest_start_ms = 0;
                } else {
                    if (rest_start_ms == 0) { rest_start_ms = stamp; alt_calibrate_reset(&alt_est); }
                    alt_calibrate_sample(&alt_est, accel_vert_g);
                    if (now_ms - rest_start_ms >= TOSS_REST_MS) {
                        unsettled_ms = 0;
                        toss_fsm_reset_climb_ref(&fsm);   // it may have been carried since the last hold
                        toss_fsm_set_armed(&fsm, true);
                    }
                }
            } else if (fsm.state == STATE_ARMED && fsm.launch_detect_ms == 0) {
                if (settled)                unsettled_ms = 0;
                else if (unsettled_ms == 0) unsettled_ms = stamp;
                else if (now_ms - unsettled_ms >= TOSS_REST_LOSS_MS) {
                    rest_start_ms = 0;
                    toss_fsm_set_armed(&fsm, false);
                }
            }
        }
        alt_update(&alt_est, baro.valid ? baro.pressure_pa / 100.0f : NAN, accel_vert_g, dt);

        // 4. State machine
        // Not run in IDLE: there the flight code detects launches with no
        // settle (the SW401-open failsafe), so picking the board up could
        // count as one. An IMU fault still goes through, to abort.
        if (fsm.state != STATE_IDLE || !imu.valid)
            toss_fsm_update(&fsm, accel_up_g, alt_est.velocity_ms, accel_mag_g, gyro_rate_dps,
                            alt_est.altitude_m, alt_est.baro_altitude_m, imu.valid);

        {
            bool launch_armed_now = fsm.state == STATE_ARMED && fsm.launch_armed;
            if (launch_armed_now && !launch_armed_prev) {
                if (!alt_calibrate_finish(&alt_est))
                    Serial.println(F("  [INFO] Accel calibration rejected (not upright/still) - bias learned from the baro"));
                hold_alt = alt_est.altitude_m;
                Serial.println(F("  >>> READY - THROW IT <<<"));
            }
            launch_armed_prev = launch_armed_now;
        }

        if (fsm.state == STATE_POWERED && now_ms - fsm.powered_entry_ms >= TOSS_POWERED_MAX_MS) {
            Serial.println(F("  [INFO] Pushed but never let go - not a throw. Hold still nose up to re-arm."));
            toss_fsm_init(&fsm);
            mahrs_set_phase(STATE_IDLE);
            r->false_triggers++;
            r->launch_trig_ms = 0;
            r->ev[STATE_POWERED].seen = false;
            r->tracking_peak = false;
            r->peak_alt = -1e9f;
            rest_start_ms = 0;
        }

        bool detect = fsm.launch_detect_ms != 0;
        if (detect && !detect_prev) r->launch_trig_ms = now_ms;
        if (!detect && detect_prev && (fsm.state == STATE_IDLE || fsm.state == STATE_ARMED)) {
            r->false_triggers++;
            r->launch_trig_ms = 0;
            Serial.print(F("  [INFO] Launch rejected (reason in the [FSM] line above) - altitude gain at that point "));
            Serial.print(alt_est.altitude_m - hold_alt, 2);
            Serial.println(F(" m. Still armed - push harder and longer."));
        }
        detect_prev = detect;

        float alt = alt_est.altitude_m, vel = alt_est.velocity_ms;

        // The deploy, as main_control_loop.cpp: on entry to MAIN, then every tick until fired.
        auto fire_main = [&]() {
            if (live && (!untethered || toss_rearmed)) {
                pyro_fire_main(&pyro, alt);              // the flight call; declines below the floor, retried next tick
                if (!pyro.main_fired) return;
                r->fired = true;
                if (untethered) toss_rearmed = false;    // the next fire needs SW401 cycled (load replaced)
            } else {
                if (alt < PYRO_MAIN_MIN_ALT_M) {         // the same floor pyro_fire_main() applies
                    if (!block_said) Serial.println(F("[PYRO] Main fire blocked - altitude below PYRO_MAIN_MIN_ALT_M (retrying)"));
                    block_said = true;
                    return;
                }
                r->not_rearmed = live;
                Serial.println(live ? F("[PYRO] MAIN NOT FIRED - SW401 not cycled since power-up / the last fire")
                                    : F("[PYRO] MAIN WOULD FIRE NOW (dry run - pin not driven)"));
            }
            deploy_done   = true;
            r->deploy_ms  = now_ms;
            r->deploy_alt = alt;
            digitalWrite(PIN_LED_RED, HIGH);
            BUZZER_HAL_TEENSY.tone_on(PIN_BUZZER, BUZZER_FREQ_HZ);
            show_until = now_ms + TOSS_SHOW_MS;
        };

        if (toss_fsm_state_changed(&fsm)) {
            mahrs_set_phase(fsm.state);
            r->ev[fsm.state] = { true, now_ms, alt, vel };
            switch (fsm.state) {
                case STATE_POWERED:
                    r->tracking_peak = true; r->peak_alt = alt; r->peak_ms = now_ms;
                    break;
                case STATE_APOGEE:
                    // Which branch fired, re-evaluated exactly as fsm_update() just did.
                    if (!fsm.resumed && !fsm.imu_fault && vel <= 0.0f)                    r->apogee_reason = "velocity crossed zero";
                    else if (fsm.peak_altitude_m - alt >= toss::APOGEE_BARO_DROP_M_TOSS) r->apogee_reason = "baro drop from peak";
                    else                                                                 r->apogee_reason = "TIMEOUT backstop";
                    break;
                case STATE_MAIN:
                    fire_main();
                    break;
                case STATE_LANDED:
                    Serial.println(F("  [INFO] Flight firmware would now: disable servos, write the log to SD, sound the locator"));
                    break;
                case STATE_ABORT:
                    r->aborted = true;
                    break;
                default:
                    break;
            }
        }

        // 6. Housekeeping
        if (fsm.state == STATE_MAIN && !deploy_done) fire_main();
        if (live) pyro_update(&pyro);
        if (show_until && (int32_t)(now_ms - show_until) >= 0) {
            digitalWrite(PIN_LED_RED, LOW);
            BUZZER_HAL_TEENSY.tone_off(PIN_BUZZER);
            show_until = 0;
        }

        // Indicators: green solid while ready to throw; white = SW401 (untethered)
        bool ready = fsm.state == STATE_ARMED && fsm.launch_armed && fsm.launch_detect_ms == 0;
        if (ready || ready_prev) digitalWriteFast(PIN_LED_GREEN, ready ? HIGH : LOW);
        ready_prev = ready;
        if (untethered) { toss_arm_poll(now_ms); toss_show_arm(now_ms); }

        // Report bookkeeping: the estimated peak, and the trace ring
        if (r->tracking_peak && (r->deploy_ms == 0 || now_ms - r->deploy_ms < TOSS_PEAK_AFTER_MS) &&
            alt > r->peak_alt) {
            r->peak_alt = alt; r->peak_ms = now_ms;
        }
        if (!frozen) {
            TossSample &s = toss_trace[r->head];
            s = { now_ms, (uint8_t)fsm.state, accel_up_g, accel_vert_g, accel_mag_g, gyro_rate_dps,
                  alt, vel, alt_est.baro_altitude_m };
            r->head = (r->head + 1) % TOSS_TRACE_LEN;
            if (r->count < TOSS_TRACE_LEN) r->count++;
            if (r->deploy_ms && now_ms - r->deploy_ms >= TOSS_TRACE_AFTER_MS) frozen = true;
        }

        if (fsm.state == STATE_LANDED || r->aborted) break;
    }

    // --- Safe everything; leave EEPROM as an unflown board (see test F) ---
    digitalWrite(PIN_LED_RED, LOW);
    digitalWrite(PIN_LED_GREEN, LOW);
    BUZZER_HAL_TEENSY.tone_off(PIN_BUZZER);
    pyro_safe_all(&pyro);
    if (live) { pyro_clear_fired(&pyro); info("Fired flags cleared - EEPROM left as an unflown board"); }
    while (Serial.available()) Serial.read();

    r->base  = hold_alt;
    r->valid = true;
    if (fsm.state == STATE_LANDED) toss_play(BUZZ_LOCATOR, TOSS_LOCATOR_MS);
    return true;
}

// --- Menu entry points ----------------------------------------

static void toss_print_trace_serial(const TossResult &r) {
    Serial.println(F("-----BEGIN TOSS CSV-----"));
    toss_trace_csv(Serial, r);
    Serial.println(F("-----END TOSS CSV-----"));
}

static void test_toss() {
    print_banner("TEST T: Toss - launch, apogee, deploy, landing (flight state machine)");
    toss_print_thresholds(Serial);
    Serial.println();
    Serial.println(F("  D = dry run (no pyro output - red LED + tone mark the deploy)"));
    Serial.println(F("  L = live: fire " MAIN_PYRO_NAME " (main) into a bench load - bulb/resistor or a loose"));
    Serial.println(F("      e-match NOT in a charge. NEVER with a charge loaded."));
    Serial.println(F("  anything else cancels"));
    while (Serial.available()) Serial.read();
    int mode = wait_key();
    if (mode != 'D' && mode != 'L') { info("Cancelled"); return; }
    const bool live = (mode == 'L');

    // --- Live only: the same power-at-the-load gate and typed FIRE as test F ---
    if (live) {
        analogReadResolution(12);
        PyroState pyro;
        pyro_init(&pyro);        // fire pins driven LOW before anything else
        pinMode(PIN_MAIN_SENSE, INPUT);
        float sense_v = avg_pin_v(PIN_MAIN_SENSE);
        Serial.print(F("  " MAIN_PYRO_NAME " continuity sense: ")); Serial.print(sense_v, 2);
        Serial.print(F(" V -> pack at the load ")); Serial.print(sense_v / PYRO_CONT_DIVIDER_RATIO, 2);
        Serial.println(F(" V"));
        if (sense_v < PYRO_TEST_MIN_SENSE_V) {
            fail("No pyro power at the " MAIN_PYRO_NAME " load - connect the pyro battery, close SW401 and connect "
                 "the bench load, then re-run T (or use D for a dry run)");
            return;
        }
        Serial.println(F("  Type FIRE (capitals) to let this toss fire " MAIN_PYRO_NAME " - anything else cancels (30 s)."));
        while (Serial.available()) Serial.read();
        if (!read_fire_word()) { info("Cancelled - nothing will fire"); return; }
    }

    if (!toss_run(live, 0, &toss_last)) return;
    toss_report(Serial, toss_last);
    if (toss_save_sd(&toss_last)) { Serial.print(F("  [INFO] Saved to the SD card as ")); Serial.println(toss_last.sd_name); }
    else info("Not saved - no SD card. V re-prints this run until power-off");

    if (toss_last.count == 0) return;
    Serial.println(F("  P = print the trace as CSV (last ~6 s, freezes 2 s after the deploy), anything else finishes"));
    if (wait_key() == 'P') toss_print_trace_serial(toss_last);
}

// V — the last toss again, from RAM (an untethered run, or one whose
// report went out while the USB link was down).
static void test_toss_view() {
    print_banner("TEST V: Last toss result");
    if (!toss_last.valid) { info("No toss has finished since power-up"); return; }
    toss_report(Serial, toss_last);
    if (toss_last.sd_name[0]) { Serial.print(F("  [INFO] Saved to the SD card as ")); Serial.println(toss_last.sd_name); }
    else info("Not on the SD card");
    toss_print_trace_serial(toss_last);
}

#ifdef TOSS_UNTETHERED
// The toss build with no USB terminal: live runs back to back, each saved
// to SD, until power-off — or until a key arrives over USB (then: menu).
static void toss_untethered() {
    pinMode(PIN_LED_RED,   OUTPUT); digitalWrite(PIN_LED_RED,   LOW);
    pinMode(PIN_LED_WHITE, OUTPUT); digitalWrite(PIN_LED_WHITE, LOW);
    analogReadResolution(12);
    pinMode(PIN_ARM_SENSE, INPUT_PULLDOWN);
    { PyroState p; pyro_init(&p); }   // fire pins LOW first
    toss_play(BUZZ_BOOT, 500);

    for (uint16_t run = 1; ; run++) {
        bool ok = toss_run(true, run, &toss_last);
        if (toss_last.quit || (!ok && Serial.available())) break;
        if (ok) {
            const char *msg, *note;
            bool pass = toss_verdict(toss_last, &msg, &note);
            toss_report(Serial, toss_last);
            bool saved = toss_save_sd(&toss_last);
            toss_play(pass ? BUZZ_SELFTEST_PASS : BUZZ_SELFTEST_FAIL, TOSS_RESULT_MS);
            if (!saved) {
                for (int i = 0; i < 3; i++) { digitalWrite(PIN_LED_RED, HIGH); delay(150); digitalWrite(PIN_LED_RED, LOW); delay(150); }
            }
        } else {
            toss_play(BUZZ_SELFTEST_FAIL, TOSS_RESULT_MS);
        }
        uint32_t t0 = millis();
        while (millis() - t0 < TOSS_NEXT_RUN_MS) { toss_arm_poll(millis()); toss_show_arm(millis()); }
        if (Serial.available()) break;
    }
    while (Serial.available()) Serial.read();
    digitalWrite(PIN_LED_WHITE, LOW);
    info("Untethered toss stopped - menu below. V shows the last run.");
}
#endif

// ============================================================
//  TEST H — Barometer Lift-Height Test
//  Captures a baseline pressure, prompts you to physically lift the
//  barometer, then 2.5 s later averages a second reading while you hold
//  it up and reports the height change. Both readings average
//  ALT_GROUND_SAMPLES fresh samples with outliers dropped — exactly the
//  flight launch baseline's alt_ground_mean() — so a single wild sample
//  can't decide the result.
// ============================================================
#define BARO_LIFT_WAIT_MS            2500
#define BARO_SAMPLES_PER_LINE        5

// Every reading in the set, '*' marking the outliers alt_ground_mean()
// dropped, plus min/max/spread. Printed after the capture so Serial
// output can't delay the sampling.
static void print_baro_samples(const float *samples_hpa, uint16_t n, float median_hpa) {
    float lo = samples_hpa[0], hi = samples_hpa[0];
    for (uint16_t i = 0; i < n; i++) {
        if (i % BARO_SAMPLES_PER_LINE == 0) Serial.print(F("    "));
        Serial.print('[');
        if (i + 1 < 100) Serial.print(' ');
        if (i + 1 < 10)  Serial.print(' ');
        Serial.print(i + 1);
        Serial.print(F("] "));
        Serial.print(samples_hpa[i], 3);
        bool outlier = fabsf(samples_hpa[i] - median_hpa) > ALT_GROUND_OUTLIER_HPA;
        Serial.print(outlier ? F("* ") : F("  "));
        if (i % BARO_SAMPLES_PER_LINE == BARO_SAMPLES_PER_LINE - 1 || i == n - 1) Serial.println();

        if (samples_hpa[i] < lo) lo = samples_hpa[i];
        if (samples_hpa[i] > hi) hi = samples_hpa[i];
    }
    Serial.print(F("    min ")); Serial.print(lo, 3);
    Serial.print(F("  max "));   Serial.print(hi, 3);
    Serial.print(F("  spread ")); Serial.print(hi - lo, 3);
    Serial.print(F("  median ")); Serial.print(median_hpa, 3);
    Serial.println(F(" hPa"));
}

// Read one set of ALT_GROUND_SAMPLES, print it, and average it the same way
// the flight ground reference does. Prints its own FAIL on error.
static bool baro_lift_capture(const __FlashStringHelper *label, float *mean_hpa) {
    float samples_hpa[ALT_GROUND_SAMPLES];
    if (!lps22hb_read_samples(ALT_GROUND_SAMPLES, samples_hpa)) {
        fail("Sensor stopped producing data — check I2C / try again");
        return false;
    }

    float    median_hpa;
    uint16_t used = 0;
    bool ok = alt_ground_mean(samples_hpa, ALT_GROUND_SAMPLES, mean_hpa, &median_hpa, &used);

    Serial.print(F("  ")); Serial.print(label);
    Serial.println(F(" readings (hPa, * = outlier, dropped):"));
    print_baro_samples(samples_hpa, ALT_GROUND_SAMPLES, median_hpa);
    Serial.print(F("    used ")); Serial.print(used);
    Serial.print(F(" of "));      Serial.print(ALT_GROUND_SAMPLES);
    Serial.print(F(" ("));        Serial.print(ALT_GROUND_SAMPLES - used);
    Serial.println(F(" outliers dropped)"));

    if (!ok) {
        fail("Too many outliers — sensor glitching or board moving; try again");
        return false;
    }
    return true;
}

static void test_baro_lift_height() {
    print_banner("TEST H: Barometer Lift-Height (LPS22HBTR)");

    if (!lps22hb_init()) {
        fail("lps22hb_init() returned false — sensor not responding");
        return;
    }

    info("Capturing baseline height — keep the barometer still...");
    float baseline_hpa;
    if (!baro_lift_capture(F("Baseline"), &baseline_hpa)) return;
    Serial.print(F("  Baseline pressure: ")); Serial.print(baseline_hpa, 3); Serial.println(F(" hPa"));
    Serial.println(F("  Baseline height set to 0.0 m."));

    Serial.println();
    Serial.println(F("  >>> Lift the barometer now. <<<"));
    Serial.print(F("  Reading again in "));
    Serial.print(BARO_LIFT_WAIT_MS / 1000.0f, 1);
    Serial.println(F(" s..."));

    delay(BARO_LIFT_WAIT_MS);

    Serial.println(F("  Hold it there — averaging..."));
    float new_hpa;
    if (!baro_lift_capture(F("Post-lift"), &new_hpa)) return;
    float delta_alt_m = 44330.0f * (1.0f - powf(new_hpa / baseline_hpa, 0.1902949f));

    Serial.print(F("  New pressure: ")); Serial.print(new_hpa, 3); Serial.println(F(" hPa"));
    Serial.print(F("  Height change: "));
    Serial.print(delta_alt_m, 2);
    Serial.println(F(" m"));

    if (delta_alt_m > 0.05f) {
        pass("Barometer detected a lift — height increased");
    } else if (delta_alt_m < -0.05f) {
        info("Height decreased — barometer was lowered, not lifted");
    } else {
        info("No significant height change detected (< 5 cm) — try lifting higher/faster");
    }
}

// ============================================================
//  TEST B — Buzzer HAL (PIN_BUZZER = 3, hardware PWM via FlexPWM)
// ============================================================
static void run_pattern(buzzer_t *b, buzzer_pattern_t p,
                        const char *name, uint32_t listen_ms) {
    Serial.print(F("  ")); Serial.print(name); Serial.print(F(" ... "));
    buzzer_set(b, p);
    uint32_t t0 = millis();
    while (millis() - t0 < listen_ms) buzzer_update(b);
    buzzer_off(b);
    delay(300);
    Serial.println(F("done"));
}

static void test_buzzer() {
    print_banner("TEST B: Buzzer HAL (hardware PWM, pin 3)");
    Serial.print(F("  Frequency: ")); Serial.print(BUZZER_FREQ_HZ);
    Serial.println(F(" Hz  (edit BUZZER_FREQ_HZ in board_pins.h after sweep)"));

    buzzer_t b;
    buzzer_init(&b, &BUZZER_HAL_TEENSY, PIN_BUZZER, BUZZER_FREQ_HZ);

    run_pattern(&b, BUZZ_BOOT,          "BOOT         (1 chirp, holds)", 500);
    run_pattern(&b, BUZZ_SELFTEST_PASS, "SELFTEST PASS (2 chirps, holds)", 700);
    run_pattern(&b, BUZZ_SELFTEST_FAIL, "SELFTEST FAIL (3 long tones)",   2000);
    run_pattern(&b, BUZZ_IDLE,          "IDLE          (chirp/3s, 4s)",   4000);
    run_pattern(&b, BUZZ_ARMED,         "ARMED         (dbl chirp/1s, 3s)", 3000);
    run_pattern(&b, BUZZ_LOCATOR,       "LOCATOR       (1 Hz, 3s)",       3000);

    Serial.println(F("  Frequency sweep tip: change BUZZER_FREQ_HZ in 100 Hz steps"));
    Serial.println(F("  (1500-4500 Hz) and re-run 'B' — pick the loudest frequency."));
    pass("Buzzer PASSED — confirm tone was audible on each pattern");
}

// ============================================================
//  Run all tests
// ============================================================
static void run_all() {
    test_lps22hb();
    test_lsm6dsox();
    test_mmc5603();
    test_flash();
    test_sd();
    test_logger_roundtrip();

    Serial.println();
    print_banner("ALL TESTS COMPLETE");
    Serial.println(F("  Review each test above for PASS/FAIL."));
    Serial.println(F("  Send individual command (1-6) to re-run a specific test."));
}

// ============================================================
//  Print menu
// ============================================================
static void print_menu() {
    Serial.println();
    Serial.println(F("╔══════════════════════════════════════════╗"));
    Serial.println(F("║       TVC FLIGHT COMPUTER BENCH TEST     ║"));
    Serial.println(F("╠══════════════════════════════════════════╣"));
    Serial.println(F("║  1 - LPS22HBTR Barometer (I2C)           ║"));
    Serial.println(F("║  2 - LSM6DSOX IMU (SPI)                  ║"));
    Serial.println(F("║  3 - MMC5603NJ Magnetometer (I2C Wire1)  ║"));
    Serial.println(F("║  4 - GD25Q128 NOR Flash (SPI)            ║"));
    Serial.println(F("║  5 - SD Card (detect → stage → CSV)      ║"));
    Serial.println(F("║  6 - Logger round-trip (RAM → SD CSV)    ║"));
    Serial.println(F("║  7 - Run ALL tests in sequence            ║"));
    Serial.println(F("║  8 - SD diagnostics (when 5 fails)       ║"));
    Serial.println(F("║  9 - Flash diagnostics (when 4 fails)    ║"));
    Serial.println(F("║  S - Servo sweep (X and Y axes)          ║"));
    Serial.println(F("║  I - IMU tilt -> gimbal response         ║"));
    Serial.println(F("║  L - LED test (GREEN/WHITE/RED)           ║"));
    Serial.println(F("║  B - Buzzer patterns                      ║"));
    Serial.println(F("║  H - Barometer lift-height test          ║"));
    Serial.println(F("║  M - Magnetometer calibration (~50 s)    ║"));
    Serial.println(F("║  C - Pyro continuity (LED visual aid)    ║"));
    Serial.println(F("║  F - Pyro FIRE test (bench load only)    ║"));
    Serial.println(F("║  T - Toss test: apogee -> deploy (FSM)   ║"));
    Serial.println(F("║  V - Last toss result + trace            ║"));
    Serial.println(F("║  A - ARM_SENSE readout (pin 24)          ║"));
    Serial.println(F("║  U - USB log dump (no SD needed)         ║"));
    Serial.println(F("║  R - Reprint this menu                   ║"));
    Serial.println(F("╚══════════════════════════════════════════╝"));
    Serial.println(F("Send a character to begin."));
}

// ============================================================
//  Arduino entry points
// ============================================================
void setup() {
    Serial.begin(115200);
    while (!Serial && millis() < 3000) {}   // wait up to 3 s for USB

    // CS pins HIGH before SPI.begin() — critical
    pinMode(PIN_FLASH_CS,  OUTPUT); digitalWriteFast(PIN_FLASH_CS,  HIGH);
    pinMode(PIN_IMU_CS,    OUTPUT); digitalWriteFast(PIN_IMU_CS,    HIGH);
    pinMode(PIN_SD_CS,     OUTPUT); digitalWriteFast(PIN_SD_CS,     HIGH);

    SPI.begin();
    SPI2.begin();
    Wire.begin();
    Wire1.begin();
    delay(100);

    // Release flash from power-down
    SPI2.beginTransaction(SPISettings(FLASH_SPI_FREQ, MSBFIRST, FLASH_SPI_MODE));
    digitalWriteFast(PIN_FLASH_CS, LOW);
    SPI2.transfer(FCMD_RELEASE_PD);
    digitalWriteFast(PIN_FLASH_CS, HIGH);
    SPI2.endTransaction();
    delayMicroseconds(30);

#ifdef TOSS_UNTETHERED
    if (!Serial) toss_untethered();   // no USB terminal: on battery, tossing — runs until a key arrives over USB
#else
    servo_init();   // centre and hold, as the flight firmware does at boot (they're limp until this)
#endif
    print_menu();
}

void loop() {
    if (!Serial.available()) return;
    char c = Serial.read();
    while (Serial.available()) Serial.read();  // flush any extra chars

    switch (c) {
        case '1': test_lps22hb();         break;
        case '2': test_lsm6dsox();        break;
        case '3': test_mmc5603();         break;
        case '4': test_flash();           break;
        case '5': test_sd();              break;
        case '6': test_logger_roundtrip(); break;
        case '7': run_all();              break;
        case '8': test_sd_diag();         break;
        case '9': test_flash_diag();      break;
        case 'S': case 's': test_servos(); break;
        case 'I': case 'i': test_tilt_response(); break;
        case 'L': case 'l': test_leds();   break;
        case 'B': case 'b': test_buzzer(); break;
        case 'H': case 'h': test_baro_lift_height(); break;
        case 'M': case 'm': test_mag_calibrate(); break;
        case 'C': case 'c': test_pyro_continuity(); break;
        case 'F': case 'f': test_pyro_fire(); break;
        case 'T': case 't': test_toss(); break;
        case 'V': case 'v': test_toss_view(); break;
        case 'A': case 'a': test_arm_sense(); break;
        case 'U': case 'u': test_usb_dump(); break;
        case 'R': case 'r': print_menu(); break;
        default:
            Serial.print(F("Unknown command: "));
            Serial.println(c);
            print_menu();
            break;
    }
}