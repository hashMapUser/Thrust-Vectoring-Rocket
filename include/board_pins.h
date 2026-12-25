#pragma once

// Teensy 4.0 pin assignments for FC V2.
// This is the ONLY file that defines pin numbers.
// Do not add #define *_PIN anywhere else.

// --- SPI0 (IMU — LSM6DSOX) ---
#define PIN_IMU_CS       10
#define PIN_IMU_MOSI     11
#define PIN_IMU_MISO     12
#define PIN_IMU_SCK      13

// --- SPI1 (microSD) ---
#define PIN_SD_CS        0
#define PIN_SD_MISO      1
#define PIN_SD_MOSI      26
#define PIN_SD_SCK       27
#define PIN_SD_CD        7    // card detect — plain INPUT (R701 pulls up); LOW = card present

// --- SPI2 (NOR flash — GD25Q128) ---
#define PIN_FLASH_MISO   34
#define PIN_FLASH_MOSI   35
#define PIN_FLASH_CS     36
#define PIN_FLASH_SCK    37

// --- I2C0 Wire (barometer — LPS22HB) ---
#define PIN_BARO_SDA     18
#define PIN_BARO_SCL     19

// --- I2C1 Wire1 (magnetometer — MMC5603NJ) ---
#define PIN_MAG_SCL      16
#define PIN_MAG_SDA      17

// --- PWM (TVC servos) ---
#define PIN_SERVO_X      5
#define PIN_SERVO_Y      6

// --- Digital outputs ---
#define PIN_BUZZER       3
// Measured resonant peak for this board's transducer.
// Sweep 1500-4500 Hz on the bench and update to the loudest frequency.
#define BUZZER_FREQ_HZ   2500   /* SMT-0840-T — re-measure with the bench sweep ('B') and tune if this board's peak differs */
#define PIN_PYRO1_FIRE   32   // which channel does what: see PYRO CHANNEL ROLES below
#define PIN_PYRO2_FIRE   31

// --- Status LEDs ---
#define PIN_LED_GREEN    4
#define PIN_LED_WHITE    33
#define PIN_LED_RED      30

// --- Arming sense (analog in, A10) ---
// ~2.69 V armed (SW401 closed, PYRO_PWR present), 0 V safe
#define PIN_ARM_SENSE    24

// --- Pyro continuity sense (analog in) ---
// Both channels have ADC (A8/A9) and populated 15K/5.1K dividers — see
// pyro_check_continuity() in pyro.cpp. Only the main chute channel is
// checked this flight; the other is unused.
#define PIN_PYRO1_SENSE  22   // A8
#define PIN_PYRO2_SENSE  23   // A9

// --- PYRO CHANNEL ROLES ---
// The one place that says which channel fires the main chute; everything
// else uses these names. Main moved to PYRO2 on 2026-12-24: PYRO1's sense
// pin has lost its divider on this board, so its e-match can't be checked.
// The hold-down build never fires the main and keeps the motor igniter on
// PYRO2 — so take the ejection charge off PYRO2 before using that build.
#ifdef HOLD_DOWN_TEST
#define PIN_MAIN_FIRE    PIN_PYRO1_FIRE
#define PIN_MAIN_SENSE   PIN_PYRO1_SENSE
#define PIN_AUX_FIRE     PIN_PYRO2_FIRE
#define MAIN_PYRO_NUM    1
#define MAIN_PYRO_NAME   "PYRO1"
#define AUX_PYRO_NAME    "PYRO2"
#else
#define PIN_MAIN_FIRE    PIN_PYRO2_FIRE
#define PIN_MAIN_SENSE   PIN_PYRO2_SENSE
#define PIN_AUX_FIRE     PIN_PYRO1_FIRE
#define MAIN_PYRO_NUM    2
#define MAIN_PYRO_NAME   "PYRO2"
#define AUX_PYRO_NAME    "PYRO1"
#endif

// --- Documented-only pins (do not drive during flight) ---
// PIN_BAT_VOLTAGE    = 14  (A0, analog — no firmware use this revision)
