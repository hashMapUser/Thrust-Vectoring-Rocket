// ============================================================
//  drop_test.cpp
//
//  Parachute drop test: toss the rocket off a high point (a parking deck)
//  and fire the ejection charge when the barometer sees it falling.
//
//  Sequence
//    1. Power on with SW401 OPEN. Nothing is live; the buzzer is silent.
//    2. At the drop point, close SW401: continuity check, armed chirps
//       (double = e-match OK, triple = e-match OPEN), flash log starts.
//       Hold the rocket roughly still for DROP_SETTLE_MS.
//    3. One long beep: drop detection is live. Toss the rocket within
//       DROP_WINDOW_MS. After that it times out (one chirp every 3 s) and
//       fires nothing; open and close SW401 to start again.
//    4. Falling: once the baro altitude is DROP_TRIGGER_M below a slowly
//       tracking reference AND falling faster than DROP_RATE_MS, held for
//       DROP_HOLD_SAMPLES baro samples, both pyro channels fire.
//    5. DROP_LOG_AFTER_MS later the log is copied to the SD card and the
//       1 Hz locator beep starts. Open SW401 before picking it up; close
//       it again for another drop (no reboot needed).
//    Opening SW401 at any point stops detection and copies the log to SD.
//
//  Why those numbers (checked offline against free falls with drag and
//  0.3 m of baro noise): a fall fires 0.75-0.9 s after release, ~3.5 m
//  below the release height (~1.0 s if tossed upward first). Carrying the
//  armed rocket down stairs, riding a 2.5 m/s elevator, or dropping it
//  1.5 m from your hands never fires: the 2 m drop needs a real fall, and
//  the 5 m/s rate needs one longer than a person or an elevator manages.
//  The accelerometer is logged but not used: a tumbling rocket doesn't
//  read a clean 0 g.
//
//  SAFETY: SW401 physically cuts pyro power — keep it OPEN until you are
//  at the edge and ready, and open it again before picking the rocket up.
//
//  Build/flash: pio run -e drop_test -t upload. Not flight firmware.
// ============================================================

#include <Arduino.h>
#include <SPI.h>
#include <Wire.h>
#include <math.h>
#include "Watchdog_t4.h"

#include "board_pins.h"
#include "lsm6dsox.h"
#include "lps22hb.h"
#include "alt_estimator.h"   // pressure_to_altitude()
#include "pyro.h"
#include "buzzer.h"
#include "logger.h"

extern "C" const buzzer_hal_t BUZZER_HAL_TEENSY;

// --------------------------------------------------------
// TEST SETTINGS
// --------------------------------------------------------
#define DROP_SETTLE_MS       10000   // after SW401 closes, before detection is live
#define DROP_WINDOW_MS       600000  // detection stays live this long (10 min), then times out
#define DROP_TRIGGER_M       2.0f    // this far below the reference...
#define DROP_RATE_MS         5.0f    // ...and falling at least this fast...
#define DROP_HOLD_SAMPLES    3       // ...for this many baro samples in a row (75 Hz)
#define DROP_SMOOTH_TAU_S    0.05f   // baro altitude smoothing
#define DROP_RATE_WINDOW     22      // samples (~0.3 s at 75 Hz) the fall rate is measured over
#define DROP_REF_TAU_S       2.0f    // reference follows slow changes (walking, wind)
#define DROP_LOG_AFTER_MS    20000   // keep logging this long after firing, then save to SD
#define DROP_FIRE_BOTH       1       // 1: fire PYRO1 and PYRO2; 0: main channel only

#define LOOP_INTERVAL_US     8000    // 125 Hz

// ARM_SENSE (same divider and threshold as the flight firmware)
#define ARM_SENSE_DIVIDER_RATIO 0.3197f
#define ARM_SENSE_ARMED_V       1.2f
#define ARM_DEBOUNCE_MS         100

typedef enum { DT_SAFE, DT_SETTLING, DT_LIVE, DT_TIMED_OUT, DT_FIRED, DT_DONE } DropState;
static const char *const DT_NAMES[] = { "SAFE", "SETTLING", "LIVE", "TIMED OUT", "FIRED", "DONE" };

// Logged flight_state codes, so flight_plot.m colours the phases.
static uint8_t log_state(DropState s) {
    switch (s) {
        case DT_SAFE:      return STATE_IDLE;
        case DT_SETTLING:
        case DT_LIVE:
        case DT_TIMED_OUT: return STATE_ARMED;
        case DT_FIRED:     return STATE_MAIN;
        default:           return STATE_LANDED;
    }
}

static WDT_T4<WDT3> wdt;
static GyroBias     gyro_bias;
static PyroState    pyros;
static buzzer_t     buzz;

static DropState state       = DT_SAFE;
static uint32_t  state_ms    = 0;
static bool      cont_open   = false;

static bool      arm_raw_prev = false, arm_now = false, arm_prev = false, seen_open = false;
static uint32_t  arm_edge_ms  = 0;

// Baro drop detector
static float     alt_f      = NAN;    // smoothed baro altitude [m]
static float     ref_m      = NAN;    // slowly tracking reference [m]
static float     hist[DROP_RATE_WINDOW + 1];
static uint8_t   hist_n     = 0, hist_i = 0;
static float     rate_ms    = 0;      // + = up
static float     drop_m     = 0;      // reference - altitude (+ = below)
static uint8_t   held       = 0;
static uint32_t  last_baro_ms = 0;
static float     peak_drop_m = 0, peak_fall_ms = 0;   // reported after the test
static float     deck_m     = NAN;    // smoothed altitude when detection went live (logged altitude zero)

static void set_state(DropState s, uint32_t now) {
    state    = s;
    state_ms = now;
    Serial.print("[DROP] -> ");
    Serial.println(DT_NAMES[s]);
    logger_checkpoint((FlightState)log_state(s), -drop_m);
}

static void detector_reset() {
    alt_f = ref_m = NAN;
    hist_n = hist_i = 0;
    rate_ms = drop_m = 0;
    held = 0;
    last_baro_ms = 0;
    peak_drop_m = peak_fall_ms = 0;
    deck_m = NAN;
}

// One new baro sample. True when the fall condition has held long enough.
static bool detector_sample(float pressure_hpa, uint32_t now) {
    float h  = pressure_to_altitude(pressure_hpa);
    float dt = last_baro_ms ? (now - last_baro_ms) / 1000.0f : 1.0f / 75.0f;
    if (dt > 0.1f) dt = 0.1f;
    last_baro_ms = now;

    if (isnan(alt_f)) { alt_f = ref_m = h; }
    alt_f += dt / (DROP_SMOOTH_TAU_S + dt) * (h - alt_f);

    hist[hist_i] = alt_f;
    hist_i = (hist_i + 1) % (DROP_RATE_WINDOW + 1);
    if (hist_n < DROP_RATE_WINDOW + 1) hist_n++;
    if (hist_n == DROP_RATE_WINDOW + 1)   // hist_i is now the oldest
        rate_ms = (alt_f - hist[hist_i]) / (DROP_RATE_WINDOW * dt);

    drop_m = ref_m - alt_f;
    ref_m += dt / (DROP_REF_TAU_S + dt) * (alt_f - ref_m);

    if (drop_m > peak_drop_m)   peak_drop_m  = drop_m;
    if (-rate_ms > peak_fall_ms) peak_fall_ms = -rate_ms;

    if (drop_m >= DROP_TRIGGER_M && rate_ms <= -DROP_RATE_MS) {
        if (held < 255) held++;
    } else {
        held = 0;
    }
    return held >= DROP_HOLD_SAMPLES;
}

static inline float read_arm_sense_v() { return analogRead(PIN_ARM_SENSE) * 3.30f / 4095.0f; }

void setup() {
    Serial.begin(115200);
    while (!Serial && millis() < 3000) {}

    analogReadResolution(12);
    pinMode(PIN_ARM_SENSE, INPUT_PULLDOWN);
    pinMode(PIN_MAIN_SENSE, INPUT);
    pinMode(PIN_IMU_CS, OUTPUT);
    digitalWrite(PIN_IMU_CS, HIGH);
    pinMode(PIN_LED_RED, OUTPUT);
    pinMode(PIN_LED_GREEN, OUTPUT);
    digitalWrite(PIN_LED_RED, LOW);
    digitalWrite(PIN_LED_GREEN, LOW);

    SPI.begin();
    Wire.begin();
    delay(100);

    buzzer_init(&buzz, &BUZZER_HAL_TEENSY, PIN_BUZZER, BUZZER_FREQ_HZ);
    pyro_init(&pyros);

    bool baro_ok = lps22hb_init();
    if (!baro_ok) {
        // No baro, no test — never arm. Fast red blink.
        Serial.println("[FAULT] LPS22HB not found — the drop test needs the baro. Not arming.");
        while (true) {
            digitalWriteFast(PIN_LED_RED, ((millis() / 100) & 1) ? HIGH : LOW);
            delay(10);
        }
    }
    if (!lsm6dsox_init()) Serial.println("[WARN] LSM6DSOX not found — accel/gyro won't be logged.");
    lsm6dsox_load_bias(&gyro_bias);

    logger_set_keepalive([] { wdt.feed(); });
    logger_init();

    pyro_arm(&pyros);   // software side only — SW401 is the hardware interlock

    WDT_timings_t wdt_cfg;
    wdt_cfg.timeout = 500;
    wdt.begin(wdt_cfg);

    Serial.println();
    Serial.println("=== PARACHUTE DROP TEST ===");
    Serial.println("Close SW401 at the drop point, hold still 10 s, toss after the long beep.");
    Serial.print("Fires when the baro is ");
    Serial.print(DROP_TRIGGER_M, 1);
    Serial.print(" m down and falling faster than ");
    Serial.print(DROP_RATE_MS, 1);
    Serial.println(" m/s. Open SW401 before picking it up.");
    if (read_arm_sense_v() > ARM_SENSE_ARMED_V)
        Serial.println("[ARM] SW401 is already closed — open it, then close it to start a test.");
}

void loop() {
    static uint32_t last_us = 0;
    uint32_t now_us = micros();
    if (now_us - last_us < LOOP_INTERVAL_US) return;
    last_us = now_us;
    wdt.feed();
    uint32_t now = millis();

    // ── SW401 ──
    bool arm_raw = read_arm_sense_v() > ARM_SENSE_ARMED_V;
    if (arm_raw != arm_raw_prev) { arm_edge_ms = now; arm_raw_prev = arm_raw; }
    if (now - arm_edge_ms >= ARM_DEBOUNCE_MS) arm_now = arm_raw;
    if (!arm_now) seen_open = true;

    if (arm_now && !arm_prev && seen_open && state == DT_SAFE) {
        pyro_clear_fired(&pyros);
        float pack_v = read_arm_sense_v() / ARM_SENSE_DIVIDER_RATIO;
        cont_open = !pyro_check_continuity(PIN_MAIN_SENSE, pack_v);
        Serial.print("[ARM] SW401 CLOSED. Continuity: ");
        Serial.print(cont_open ? "OPEN" : "OK");
        Serial.print("  pack=");
        Serial.print(pack_v, 2);
        Serial.println(" V. Hold still...");
        detector_reset();
        set_state(DT_SETTLING, now);
    } else if (!arm_now && arm_prev) {
        Serial.println("[ARM] SW401 OPEN — safe.");
        bool was_done = (state == DT_DONE);
        set_state(DT_SAFE, now);
        if (!was_done) logger_save_to_sd();   // DONE already saved it
    }
    arm_prev = arm_now;

    // ── Serial ──
    if (Serial.available()) {
        char c = Serial.read();
        if (c == 'X') {
            pyro_safe_all(&pyros);
            if (state != DT_DONE && state != DT_SAFE) set_state(DT_SAFE, now);
            Serial.println("[SAFE] Detection stopped via serial.");
        } else if (c == 'U') {
            logger_usb_dump();
        } else if (c == 'C') {
            logger_clock_command();
        }
    }

    // ── Sensors ──
    LSM6DSOX_Data imu;
    lsm6dsox_read(&imu, &gyro_bias);
    lsm6dsox_to_body(&imu);
    LPS22HB_Data baro;
    lps22hb_read(&baro);   // valid only on a fresh sample

    bool fall = false;
    if (baro.valid) fall = detector_sample(baro.pressure_pa / 100.0f, now);
    else if (last_baro_ms && now - last_baro_ms > 500 && state == DT_LIVE) {
        Serial.println("[FAULT] Baro stopped — detection off, nothing will fire.");
        set_state(DT_TIMED_OUT, now);
    }

    // ── Test sequence ──
    switch (state) {
        case DT_SETTLING:
            if (now - state_ms >= DROP_SETTLE_MS) {
                set_state(DT_LIVE, now);
                deck_m = alt_f;
                Serial.println("[DROP] DETECTION LIVE — toss it.");
            }
            break;
        case DT_LIVE:
            if (fall) {
                pyro_fire_main(&pyros, 1.0f);
#if DROP_FIRE_BOTH
                pyro_fire_drogue(&pyros);
#endif
                Serial.print("[DROP] FALL DETECTED — fired. ");
                Serial.print(drop_m, 2);
                Serial.print(" m below the reference, falling ");
                Serial.print(-rate_ms, 1);
                Serial.println(" m/s.");
                set_state(DT_FIRED, now);
            } else if (now - state_ms >= DROP_WINDOW_MS) {
                Serial.println("[DROP] No drop within 10 min — timed out, nothing will fire. "
                               "Open and close SW401 to start again.");
                set_state(DT_TIMED_OUT, now);
            }
            break;
        case DT_FIRED:
            if (now - state_ms >= DROP_LOG_AFTER_MS) {
                set_state(DT_DONE, now);
                Serial.print("[DROP] Peak drop below the reference ");
                Serial.print(peak_drop_m, 1);
                Serial.print(" m, peak fall rate ");
                Serial.print(peak_fall_ms, 1);
                Serial.println(" m/s.");
                logger_save_to_sd();   // also leaves the flash ready for the next drop
            }
            break;
        default:
            break;
    }

    pyro_update(&pyros);

    // ── Buzzer and LEDs ──
    {
        buzzer_pattern_t want = BUZZ_SILENT;
        if (state == DT_DONE)                           want = BUZZ_LOCATOR;
        else if (arm_now) {
            if (state == DT_LIVE && now - state_ms < 2000) want = BUZZ_LAUNCH_READY;
            else if (state == DT_TIMED_OUT)             want = BUZZ_IDLE;
            else if (state == DT_FIRED)                 want = BUZZ_LOCATOR;
            else                                        want = cont_open ? BUZZ_CONT_OPEN : BUZZ_ARMED;
        }
        buzzer_set(&buzz, want);
        buzzer_update(&buzz);
        digitalWriteFast(PIN_LED_GREEN, state == DT_LIVE ? HIGH : LOW);
    }

    // ── Status over USB, 5 Hz, while a test is running ──
    {
        static uint32_t last_print = 0;
        if (state != DT_SAFE && state != DT_DONE && now - last_print >= 200) {
            last_print = now;
            Serial.printf("[DROP] %-9s drop %5.2f m  rate %6.2f m/s  |a| %4.2f g\n",
                          DT_NAMES[state], drop_m, rate_ms,
                          sqrtf(imu.ax * imu.ax + imu.ay * imu.ay + imu.az * imu.az));
        }
    }

    // ── Log ──
    if (state == DT_DONE) return;
    LogRecord rec = {};
    rec.timestamp_ms  = now;
    rec.gx = imu.gx; rec.gy = imu.gy; rec.gz = imu.gz;
    rec.ax = imu.ax; rec.ay = imu.ay; rec.az = imu.az;
    rec.mx = rec.my = rec.mz = NAN;
    rec.temperature_c = baro.valid ? baro.temperature_c : NAN;
    rec.pressure_hpa  = baro.valid ? baro.pressure_pa / 100.0f : NAN;
    rec.altitude_m    = isnan(deck_m) ? -drop_m : alt_f - deck_m;   // 0 at the drop point once live
    rec.velocity_ms   = rate_ms;    // baro fall rate, + = up
    rec.flight_state  = log_state(state);
    rec.imu_valid     = imu.valid;
    rec.baro_valid    = baro.valid;
    logger_allow_wrap(state == DT_SETTLING || state == DT_LIVE || state == DT_TIMED_OUT);
    logger_write(&rec);
}
