#include <Arduino.h>
#include <SPI.h>
#include <Wire.h>
#include "Watchdog_t4.h"

#include "board_pins.h"
#include "lsm6dsox.h"
#include "lps22hb.h"
#include "mag.h"
#include "mag_calib.h"
#include "alt_estimator.h"
#include "flight_sm.h"
#include "pid.h"
#include "servo_driver.h"
#include "pyro.h"
#include "indicator.h"
#include "buzzer.h"

extern "C" const buzzer_hal_t BUZZER_HAL_TEENSY;
#include "logger.h"
#include "telemetry.h"
#include "flight_resume.h"
#include "fault_log.h"

#ifdef SIM_MODE
#include "sim_hil.h"   // bench simulation build only — see platformio.ini [env:flight_sim]
#endif

// Forward declarations for mahrs_integration.cpp
struct RocketAttitude { float tip_a; float tip_b; float spin; };
void mahrs_init();
void mahrs_seed_from_accel(float ax, float ay, float az);
bool mahrs_align_heading(float mx, float my, float mz);
void mahrs_set_phase(FlightState phase);
void mahrs_tick(const LSM6DSOX_Data *imu, const mag_data *mag);
void mahrs_get_attitude(RocketAttitude *out);
void mahrs_get_quaternion(float *q0, float *q1, float *q2, float *q3);
float mahrs_vertical_accel_g(const LSM6DSOX_Data *imu);

// --- WATCHDOG ---
static WDT_T4<WDT3> wdt;

// --- GLOBAL MODULE CONTEXTS ---
static GyroBias       gyro_bias;
static AltEstimator   alt_est;
static FlightSM       fsm;
static PIDController  pid_pitch;
static PIDController  pid_yaw;
static PyroState      pyros;
static IndicatorState indicator;
static buzzer_t       buzz;

// --- TIMING ---
const uint32_t LOOP_INTERVAL_US = 8000;  // 125 Hz
uint32_t last_loop_time = 0;

// --- ARMING ---
// pyro_arm() is still called unconditionally in setup() — SW401 is a
// hardware interlock that physically cuts PYRO PWR, so software arming
// state can never be the thing that blocks a deployment. What SW401
// DOES drive in software: clearing the EEPROM "fired" flags for a new
// flight, the STATE_IDLE<->STATE_ARMED display state, and the ARMED /
// continuity-open buzzer feedback. See the arming-switch block in loop(),
// and section 6 for the buzzer, which follows the ARM_SENSE level.
//
// Edges of the arming settle window (ARM_SETTLE_MS), which is also the
// accel bias calibration window: cal_window_prev — the window running,
// opened fresh on each arming edge; launch_armed_prev — its successful end,
// which locks the calibration in.
static bool cal_window_prev   = false;
static bool launch_armed_prev = false;

// Long beep when the settle window ends (launch detection live). Covers
// the BUZZ_LAUNCH_READY pattern (200 ms gap + 1.5 s tone) plus a short
// silence before the armed chirps resume.
#define BUZZ_LAUNCH_READY_MS 2000
static uint32_t ready_beep_ms = 0;       // 0 = not playing

#ifdef HOLD_DOWN_TEST
// Hold-down (static fire) test on a pitch/yaw pivot stand. After the 30 s
// arming settle, a HOLD_COUNTDOWN_MS countdown (1 Hz beeps, fast beeps for
// the last HOLD_COUNTDOWN_FAST_MS), then the board fires the igniter on
// PYRO2 and the flight controller steers for HOLD_BURN_WINDOW_MS. PYRO1
// (the ejection charge) never fires in this build. Abort: send X, or open
// SW401 before the countdown ends.
#define HOLD_COUNTDOWN_MS       30000
#define HOLD_COUNTDOWN_FAST_MS  5000
#define HOLD_BURN_WINDOW_MS     6000    // F-15 burns ~3.5 s, plus igniter delay
static uint32_t hold_countdown_ms = 0;   // countdown start (0 = not counting)
static uint32_t hold_last_call_s  = 0;
static bool     igniter_ok        = false;
#endif

// Opening SW401 copies the flash log to the SD card (logger_save_to_sd()).
// On the pad that happens straight away. After a launch it waits until the
// rocket is clearly down — at least SW401_SAVE_MIN_FLIGHT_MS after liftoff
// and lying still for SW401_SAVE_STILL_MS (the landing detector's accel and
// gyro bands) — so a switch knocked open in the air never stalls the loop.
#define SW401_SAVE_MIN_FLIGHT_MS 30000
#define SW401_SAVE_STILL_MS      1000
static bool     sd_save_pad    = false;  // opened on the pad: copy this tick
static uint32_t sd_still_ms    = 0;      // after a launch: still since (0 = not still)
static bool     sd_flight_done = false;  // after a launch: already closed out

// ARM_SENSE divider: 10K/4.7K, ratio 0.3197. The pyro pack voltage isn't
// sensed directly on this board, but the ARM_SENSE pin gives it indirectly.
#define ARM_SENSE_DIVIDER_RATIO 0.3197f

static inline float read_arm_sense_v() {
    return analogRead(PIN_ARM_SENSE) * 3.30f / 4095.0f;
}

static inline float read_pack_voltage() {
    return read_arm_sense_v() / ARM_SENSE_DIVIDER_RATIO;
}

// SW401 debounce + edge tracking. ~2.69 V at ARM_SENSE when armed (2S
// pack), 0 V when safe — 1.2 V sits comfortably between the two.
#define ARM_SENSE_ARMED_V   1.2f
#define ARM_DEBOUNCE_MS     100

static bool     arm_raw_prev  = false;
static uint32_t arm_edge_ms   = 0;
static bool     arm_now       = false;
static bool     arm_prev      = false;
static bool     seen_disarmed = false;   // latches once SW401 has read OFF since boot
static bool     cont_open     = false;   // e-match read OPEN at the last arming edge — picks the buzzer pattern
// SW401 closed while the FSM already thinks it's flying (a false liftoff on
// the ground): the pyros are safed and the FSM aborts, because otherwise it
// carries on to "apogee" and fires the main with the switch closed. Latched
// until reboot; the buzzer plays the fault pattern so the crew knows.
static bool     arm_refused   = false;
static bool     pad_armed     = false;   // SW401 state the FSM last had on the pad — how liftoff was called
static uint32_t arm_open_ms   = 0;       // when SW401 last (debounced) opened
// After an ARMED liftoff, a re-close only counts as a hand on the switch if
// it was open this long and the rocket never got up to flight speed. A
// flickering sense line in a real flight must not cost the chute.
#define ARM_REFUSE_OPEN_MS  1000
static bool     arm_closing   = false;   // reads closed, debounce not finished — main fire waits (it's retried every loop)

// White LED heartbeat — blinks for as long as the flight firmware is
// running, so the build on the board is identifiable without a laptop.
#define HEARTBEAT_HALF_PERIOD_MS 500

static inline void heartbeat_update(uint32_t now_ms) {
    digitalWriteFast(PIN_LED_WHITE, ((now_ms / HEARTBEAT_HALF_PERIOD_MS) & 1) ? HIGH : LOW);
}

// --- FAULT REPORTING ---
// Saved to EEPROM when it happens (fault_log.h), and while the board is in
// a fault: red LED on, report repeated over USB, and with USB plugged in the
// fault tones play with SW401 open too, so the bench shows what the pad hears.
#define FAULT_REPEAT_MS 5000
extern "C" volatile uint8_t usb_configuration;   // Teensy core: nonzero once a USB host has set us up

static FaultRecord fault_now     = {};      // latest fault (or false launch waiting to be judged)
static bool        fault_active  = false;
static uint8_t     boot_stages   = 0;       // FAULT_F_STAGES / FAULT_F_OK_*

// Note whether the IMU still answers, settings intact, at a step of setup().
static void boot_stage(uint8_t ok_bit) {
    uint8_t who, ctrl1;
    lsm6dsox_probe(&who, &ctrl1);
    boot_stages |= FAULT_F_STAGES;
    if (who == LSM6DSOX_CHIP_ID && ctrl1 == LSM6DSOX_XL_833HZ_16G) boot_stages |= ok_bit;
}
static bool        fault_usb_up  = false;   // serial monitor was open last tick
static uint32_t    fault_said_ms = 0;

static void fault_capture(uint8_t cause, const LSM6DSOX_Data *d, uint32_t now_ms) {
    FaultRecord r = {};
    r.cause     = cause;
    r.flags     = boot_stages;
    r.flags    |= (usb_configuration ? FAULT_F_USB : 0) | (arm_now ? FAULT_F_ARMED : 0) |
                  (cause == FAULT_FALSE_LAUNCH && fsm.liftoff_by_climb ? FAULT_F_CLIMB : 0);
    r.uptime_ms = now_ms;
    r.pack_v    = read_pack_voltage();
    lsm6dsox_probe(&r.imu_who, &r.imu_ctrl1);
    if (d) {
        r.a[0] = d->ax; r.a[1] = d->ay; r.a[2] = d->az;
        r.g[0] = d->gx; r.g[1] = d->gy; r.g[2] = d->gz;
        r.baro_alt_m = alt_est.baro_altitude_m;
    }
    fault_now = r;
}

// Saved faults when a serial monitor opens; the live one every few seconds.
static void fault_report(uint32_t now_ms) {
    bool up = (bool)Serial;
    if (up && !fault_usb_up) {
        fault_log_dump();
        fault_said_ms = now_ms;
    } else if (up && fault_active && now_ms - fault_said_ms >= FAULT_REPEAT_MS) {
        fault_said_ms = now_ms;
        Serial.println("[FAULT] NOT FLYABLE - fault active now:");
        fault_log_print(&fault_now);
    }
    fault_usb_up = up;
}

// Accel samples averaged to seed the attitude filter at boot (~50 ms).
#define ATTITUDE_SEED_SAMPLES 25

// Magnetometer samples averaged to set the boot heading (~8 ms each).
#define HEADING_SEED_SAMPLES  8

// Rising-edge tracker for fsm.tvc_enabled — see section 5 in loop().
static bool tvc_enabled_prev = false;

// --- BENCH TELEMETRY ---
// Tick counter for TLM_DIVIDER, and the last valid baro sample —
// lps22hb_read() returns NaN on ticks with no new data, so without
// holding the last value most telemetry frames would show no pressure.
static uint8_t  tlm_tick      = 0;
static uint32_t baro_last_ms  = 0;
static float    baro_last_hpa = NAN;
static float    baro_last_c   = NAN;

// --- MAGNETOMETER ---
// Feeds the attitude filter's heading, telemetry and the log — see
// section 2 in loop().
// mag_last holds the last calibrated sample; older than MAG_STALE_MS
// and it's reported as NaN / mag_valid false.
#define MAG_STALE_MS 100
static bool     mag_ok      = false;
static MagCalib mag_cal;
static mag_data mag_last;
static uint32_t mag_last_ms = 0;

// --- GYRO BIAS TRACKING ---
// The bias saved by 'G' drifts with temperature, and with no magnetometer
// in the filter, whatever is left on the long axis integrates straight into
// spin (~0.4 deg/s measured). While the vehicle sits still on the pad, ease
// the bias toward the leftover gyro reading so it stays zeroed. Only on the
// pad (IDLE/ARMED, launch detection not started) and only after
// GYRO_TRACK_STILL_MS of stillness, so handling and flight never leak in.
// RAM only — the EEPROM calibration from 'G' is left alone.
#define GYRO_TRACK_RATE_DPS   1.0f    // leftover rate magnitude below this = still
#define GYRO_TRACK_ACCEL_TOL  0.05f   // | |accel| - 1 g | below this = not being handled
#define GYRO_TRACK_STILL_MS   2000
#define GYRO_TRACK_TAU_S      5.0f    // averaging time constant

static uint32_t gyro_still_since = 0;

// `d` is a bias-corrected sample in IMU axes — the frame gyro_bias is in —
// so call this before lsm6dsox_to_body().
static void track_gyro_bias(const LSM6DSOX_Data *d, uint32_t now_ms, float dt) {
    bool on_pad = (fsm.state == STATE_IDLE || fsm.state == STATE_ARMED) &&
                  fsm.launch_detect_ms == 0;
    float rate  = sqrtf(d->gx*d->gx + d->gy*d->gy + d->gz*d->gz);
    float accel = sqrtf(d->ax*d->ax + d->ay*d->ay + d->az*d->az);
    bool  still = on_pad && d->valid && rate < GYRO_TRACK_RATE_DPS &&
                  fabsf(accel - 1.0f) < GYRO_TRACK_ACCEL_TOL;

    if (!still)                { gyro_still_since = 0;      return; }
    if (gyro_still_since == 0) { gyro_still_since = now_ms; return; }
    if (now_ms - gyro_still_since < GYRO_TRACK_STILL_MS)    return;

    float k = dt / GYRO_TRACK_TAU_S;   // EMA: bias += k * (raw - bias), and d is raw - bias
    gyro_bias.x += k * d->gx;
    gyro_bias.y += k * d->gy;
    gyro_bias.z += k * d->gz;
}

// --- WATCHDOG RECOVERY ---
// Last time the flight record was refreshed — see flight_resume.h.
static uint32_t resume_saved_ms = 0;

// Configure the RTWDOG (WDT3) directly instead of with WDT_T4's begin().
// begin() always turns window mode on — its constrain() lifts the default
// window = 0 up to 1/32 ms before testing it — and in window mode a feed
// that comes too soon after the previous one resets the chip on the spot
// (seen on the bench: back-to-back feeds rebooted the board). Code here
// feeds in tight loops — the logger's flash/SD keepalive, the gyro
// calibration — so: no window, and any feed is valid.
// wdt.feed() writes the refresh key straight to the hardware, so it's
// unaffected. The clock is the 32 kHz LPO; past 2 s the /256 prescaler.
#define RTWDOG_CS_UPDATE   (1u << 5)
#define RTWDOG_CS_EN       (1u << 7)
#define RTWDOG_CS_CLK_LPO  (1u << 8)
#define RTWDOG_CS_RCS      (1u << 10)
#define RTWDOG_CS_ULK      (1u << 11)
#define RTWDOG_CS_PRES     (1u << 12)
#define RTWDOG_CS_CMD32EN  (1u << 13)
#define RTWDOG_CS_FLG      (1u << 14)

static void watchdog_start(uint32_t timeout_ms) {
    CCM_CCGR5 |= CCM_CCGR5_WDOG3(CCM_CCGR_ON);   // register clock
    uint32_t ticks = timeout_ms * 32u;
    bool     pres  = ticks > 0xFFFFu;
    if (pres) ticks /= 256u;
    if (ticks > 0xFFFFu) ticks = 0xFFFFu;
    if (ticks == 0)      ticks = 1;

    __disable_irq();
    if (WDOG3_CS & RTWDOG_CS_CMD32EN) {
        WDOG3_CNT = 0xD928C520;                    // unlock
    } else {
        volatile uint16_t *cnt16 = (volatile uint16_t *)(IMXRT_WDOG3_ADDRESS + 4);
        *cnt16 = 0xC520;
        *cnt16 = 0xD928;
    }
    for (int i = 0; i < 10000 && !(WDOG3_CS & RTWDOG_CS_ULK); i++) {}
    WDOG3_WIN   = 0;
    WDOG3_TOVAL = ticks;
    WDOG3_CS    = RTWDOG_CS_CMD32EN | RTWDOG_CS_CLK_LPO | RTWDOG_CS_UPDATE | RTWDOG_CS_EN |
                  RTWDOG_CS_FLG | (pres ? RTWDOG_CS_PRES : 0);
    for (int i = 0; i < 10000 && !(WDOG3_CS & RTWDOG_CS_RCS); i++) {}   // new config in effect
    __enable_irq();
}

void setup() {
    // A watchdog reset in the air must get back to the control loop fast,
    // so the slow boot steps (USB wait, SD init, 1.3 s baro average) are
    // skipped when there's a flight to resume.
    bool         wdt_boot = resume_boot_was_watchdog();
    ResumeRecord resume;
    bool         resuming = wdt_boot && resume_load(&resume);

    // 0. BOOT WATCHDOG — guard setup() itself against a hang, with a
    // timeout long enough for a ground boot (USB wait, SD card, copying a
    // flight out of flash, the 1.3 s baro average). A resume skips the slow
    // steps, so it gets a short one: a hang there must recover quickly.
    // Section 7 tightens it to 500 ms for the loop. See watchdog_start()
    // for why this doesn't use WDT_T4's begin().
    watchdog_start(resuming ? 3000 : 30000);
    logger_set_keepalive([] { wdt.feed(); });   // long SD/flash copies feed it per row

    Serial.begin(115200);
    if (!wdt_boot) {
        while (!Serial && millis() < 3000) {}
    }
    if (wdt_boot) {
        Serial.println(resuming ? "[WDT] Watchdog reset mid-flight — fast boot, resuming flight."
                                : "[WDT] Watchdog reset on the ground — normal boot.");
    }

    // 1. ANALOG + PIN SETUP
    analogReadResolution(12);   // 12-bit ADC for ARM_SENSE and pyro continuity
    // Pull-down so an unconnected ARM_SENSE reads 0 V (safe). Left as plain
    // INPUT it floats up past ARM_SENSE_ARMED_V and reads as SW401 closed —
    // bench test 'A' shows it. With the divider fitted, the ~100k sits in
    // parallel with the 4.7K and pack voltage reads ~3% low.
    pinMode(PIN_ARM_SENSE, INPUT_PULLDOWN);
    pinMode(PIN_MAIN_SENSE, INPUT);   // main-chute continuity sense; the other channel is unused this flight

    // IMU CS must be HIGH before SPI.begin() (keeps CS deasserted during bus init)
    pinMode(PIN_IMU_CS, OUTPUT);
    digitalWrite(PIN_IMU_CS, HIGH);

    SPI.begin();
    Wire.begin();
    delay(100);

    // 2. HARDWARE OUTPUTS — indicator/buzzer/pyro only. Pyro pins go LOW
    // here for safety (see pyro_init()'s own ordering requirement). The
    // buzzer stays silent until SW401 arms — boot status is shown on the
    // LEDs instead. servo_init() is deferred past sensor init — see step 3.
    indicator_init(&indicator);
    buzzer_init(&buzz, &BUZZER_HAL_TEENSY, PIN_BUZZER, BUZZER_FREQ_HZ);
    pyro_init(&pyros);

    // pyro_arm() sets the software armed flags unconditionally — SW401 is
    // the real interlock (it cuts PYRO PWR), not this. Continuity is only
    // meaningful once PYRO PWR is actually present, so it's checked at the
    // SW401 arming edge in loop(), not here — checking it at boot with the
    // switch open would always read OPEN and tell you nothing.
    pyro_arm(&pyros);
    {
        bool arm_raw_boot = read_arm_sense_v() > ARM_SENSE_ARMED_V;
        Serial.print("[PYRO] Armed (software). SW401 reads: ");
        Serial.println(arm_raw_boot ? "CLOSED (armed)" : "OPEN (safe)");
        if (arm_raw_boot) {
            Serial.println("[ARM] SW401 already closed at boot — likely a mid-flight reset. "
                            "Fired flags kept; no continuity check yet.");
        }
    }

    // Green LED — bench aid, flashed by flight_sm.cpp when launch detection arms.
    // White LED — flight-firmware heartbeat, see heartbeat_update().
    // Red LED — fast blink on a sensor-init fault.
    pinMode(PIN_LED_GREEN, OUTPUT);
    digitalWrite(PIN_LED_GREEN, LOW);
    pinMode(PIN_LED_WHITE, OUTPUT);
    digitalWrite(PIN_LED_WHITE, LOW);
    pinMode(PIN_LED_RED, OUTPUT);
    digitalWrite(PIN_LED_RED, LOW);

    // 3. SENSOR INIT — before servo_init() attaches and centers the servos.
    // That draws a current spike, and lsm6dsox_init() is a one-shot
    // WHO_AM_I check with no retry — if the spike sags the rail during
    // that window, boot fails hard with no recovery. Sense first, then
    // bring up the actuator that competes for power.
    if (!lps22hb_init()) {
        Serial.println("[WARN] LPS22HB not found — baro disabled");
    }

    // Uses the hard/soft-iron calibration saved by bench test 'M'; without
    // one, mag_load_calib() leaves it as a pass-through.
    mag_ok = mag_init();
    if (mag_ok) {
        mag_load_calib(&mag_cal);
    } else {
        Serial.println("[WARN] MMC5603NJ not found — magnetometer disabled");
    }

    if (!lsm6dsox_init()) {
        Serial.println("[FAULT] LSM6DSOX init failed — check SPI wiring");
        // In the air, carry on without it: the FSM flags the IMU fault,
        // drops TVC and still runs the baro/timeout recovery path.
        if (!resuming) {
            fault_capture(FAULT_IMU_BOOT, nullptr, millis());
            fault_log_save(&fault_now);
            fault_active = true;
        }
        if (!resuming) while (true) {
            digitalWriteFast(PIN_LED_RED, ((millis() / 100) & 1) ? HIGH : LOW);
            fault_report(millis());
            buzzer_set(&buzz, (usb_configuration || read_arm_sense_v() > ARM_SENSE_ARMED_V) ? BUZZ_FAULT : BUZZ_SILENT);
            buzzer_update(&buzz);
            wdt.feed();   // a deliberate halt on the pad, not a hang — stay here
            delay(10);
        }
    }
    lsm6dsox_load_bias(&gyro_bias);

    servo_init();
    if (!resuming) {
        delay(300);   // the servos are moving to centre: their biggest current draw at boot
        boot_stage(FAULT_F_OK_SERVO);
    }

    // 4. LOGGER — on a resume, only the flash comes back up (SD init can
    // block for seconds on a bad card): the flight keeps appending to the
    // flash log, and the next normal boot copies it to the card.
    if (!resuming) logger_init();
    else           logger_resume();
    if (!resuming) boot_stage(FAULT_F_OK_LOGGER);

    // 5. ALTITUDE ESTIMATOR INIT
    // Boot ground reference, averaged over ALT_GROUND_SAMPLES fresh baro
    // readings with outliers dropped (~1.33 s; runs before the watchdog
    // starts). This only covers the time before arming — the launch
    // baseline is re-captured on the SW401 arming edge in loop(). If baro
    // is absent, init with sea-level; in-flight bias refinement will still
    // work but altitude will be inaccurate.
    if (resuming) {
        // Same ground reference as before the reset; altitude starts at
        // the current baro reading so the apogee baro-drop check compares
        // against a real altitude, not zero.
        float samples_hpa[8];
        float now_hpa = NAN;
        if (!lps22hb_read_samples(8, samples_hpa) ||
            !alt_ground_mean(samples_hpa, 8, &now_hpa, nullptr, nullptr)) {
            now_hpa = NAN;
            Serial.println("[WARN] Baro read failed on resume — altitude starts at 0");
        }
        alt_resume(&alt_est, resume.ground_hpa, now_hpa);
    } else {
        float samples_hpa[ALT_GROUND_SAMPLES];
        float ground_hpa;
        if (!lps22hb_read_samples(ALT_GROUND_SAMPLES, samples_hpa) ||
            !alt_ground_mean(samples_hpa, ALT_GROUND_SAMPLES, &ground_hpa, nullptr, nullptr)) {
            Serial.println("[WARN] Baro ground reference failed — using sea-level, altitude unreliable");
            ground_hpa = ALT_SEA_LEVEL_HPA;
        }
        alt_init(&alt_est, ground_hpa);
    }

    // 6. FILTER & FSM INIT
    // Seed the attitude from the averaged accelerometer so the filter
    // starts at the real tilt, not at vertical. Skipped on a resume —
    // mid-flight the accelerometer reads thrust and drag, not gravity —
    // and if no valid sample arrives, which leaves it at vertical.
    mahrs_init();
    if (!resuming) {
        float sx = 0.0f, sy = 0.0f, sz = 0.0f;
        int   n  = 0;
        for (int i = 0; i < ATTITUDE_SEED_SAMPLES; i++) {
            LSM6DSOX_Data s;
            lsm6dsox_read(&s, &gyro_bias);
            lsm6dsox_to_body(&s);
            if (s.valid) { sx += s.ax; sy += s.ay; sz += s.az; n++; }
            delay(2);   // > one 833 Hz ODR period, so each read is fresh
        }
        if (n > 0) mahrs_seed_from_accel(sx / n, sy / n, sz / n);

        // Then turn it to face magnetic north. mag_read() blocks ~8 ms a
        // sample — fine here, the watchdog isn't running yet.
        if (mag_ok) {
            float mx = 0.0f, my = 0.0f, mz = 0.0f;
            int   mn = 0;
            for (int i = 0; i < HEADING_SEED_SAMPLES; i++) {
                mag_data m;
                mag_read(&m);
                if (m.valid) { mx += m.mag_x; my += m.mag_y; mz += m.mag_z; mn++; }
            }
            mag_data m = {};
            if (mn > 0) {
                mag_apply_calib(&mag_cal, mx / mn, my / mn, mz / mn, &m.mag_x, &m.mag_y, &m.mag_z);
                mag_to_body(&m);
            }
            if (mn > 0 && mahrs_align_heading(m.mag_x, m.mag_y, m.mag_z)) {
                Serial.println("[MAG] Heading set from the magnetometer (magnetic north).");
            } else {
                Serial.println("[WARN] No usable magnetometer heading at boot — heading starts at the power-up direction.");
            }
        }
    }
    fsm_init(&fsm);
    if (resuming) {
        // If the baro seed failed, altitude starts at 0 — don't compare it
        // against the old peak, or the baro-drop check fires immediately.
        float peak = isnan(alt_est.baro_altitude_m) || alt_est.altitude_m == 0.0f
                         ? 0.0f : fmaxf(resume.peak_altitude_m, alt_est.altitude_m);
        fsm_resume(&fsm, resume.state, resume.ms_since_launch, peak, resume.flight_proven);
    }
    pid_init(&pid_pitch, SERVO_PITCH_MAX_ANGLE_DEG);
    pid_init(&pid_yaw,   SERVO_YAW_MAX_ANGLE_DEG);

#ifdef SIM_MODE
    sim_after_setup(&pyros, resuming);   // EEPROM write + menu: before the 500 ms window starts
#endif

    if (!resuming) boot_stage(FAULT_F_OK_BOOT);

    // 7. WATCHDOG — tightened to 500 ms, the last step before the loop,
    // which feeds it every iteration.
    // On watchdog reset, setup() runs again: pyro pins go LOW first via
    // pyro_init(), servos centre via servo_init(), and the FSM resumes the
    // flight if one was in progress (see flight_resume.h).
    watchdog_start(500);

    Serial.println("FLIGHT COMPUTER READY. PYRO ARMED. WAITING FOR LAUNCH.");
}

void loop() {
    // ── 0. TIMING ──────────────────────────────────────────────
    uint32_t now_us = micros();
    if (now_us - last_loop_time < LOOP_INTERVAL_US) return;

    float dt = (now_us - last_loop_time) / 1000000.0f;
    last_loop_time = now_us;

    wdt.feed();   // T11: pet the watchdog every loop

    uint32_t now_ms = millis();

    // ── 1. ARMING SWITCH (SW401) ───────────────────────────────
    // The switch is the real safety interlock (it cuts PYRO PWR); this
    // block reports its state and drives EEPROM/display/buzzer side effects.
    // It gates the pyros in one case only: the switch being closed by hand
    // after a false launch on the ground, which safes them. Debounced
    // ~100 ms; threshold sits between 0 V (safe) and ~2.69 V (armed, 2S pack).
    {
        bool arm_raw = read_arm_sense_v() > ARM_SENSE_ARMED_V;
        if (arm_raw != arm_raw_prev) { arm_edge_ms = now_ms; arm_raw_prev = arm_raw; }
        if ((now_ms - arm_edge_ms) >= ARM_DEBOUNCE_MS) arm_now = arm_raw;

        if (!arm_now) seen_disarmed = true;
        if (!arm_now && arm_prev) arm_open_ms = now_ms;
        if (fsm.state == STATE_IDLE || fsm.state == STATE_ARMED) pad_armed = fsm.state == STATE_ARMED;
        bool on_ground = !pad_armed || (fsm.peak_velocity_ms <= MIN_FLIGHT_VELOCITY_MS &&
                                        now_ms - arm_open_ms >= ARM_REFUSE_OPEN_MS);

        // "On the pad" = launch hasn't even started latching. Once
        // launch_detect_ms is running (or later), SW401 transitions are
        // logged implicitly (ignored) by simply not matching this gate.
        bool on_pad = (fsm.state == STATE_IDLE || fsm.state == STATE_ARMED) &&
                      fsm.launch_detect_ms == 0;

        if (on_pad && arm_now && !arm_prev && seen_disarmed) {
            // Genuine new-flight arming edge (not "switch already on at
            // boot", which is the mid-flight-reset case — that must NOT
            // clear the fired flags; see the seen_disarmed gate).
            pyro_clear_fired(&pyros);
            float pack_v  = read_pack_voltage();
            bool  cont_ok = pyro_check_continuity(PIN_MAIN_SENSE, pack_v);
            fsm_set_armed(&fsm, true);
            cont_open = !cont_ok;
#ifdef HOLD_DOWN_TEST
            // PYRO2 carries the motor igniter; PYRO1 should be empty.
            igniter_ok = pyro_check_continuity(PIN_PYRO2_SENSE, pack_v);
            cont_open  = !igniter_ok;   // triple chirp = igniter OPEN
            Serial.print("[HOLD] Igniter (PYRO2) continuity: ");
            Serial.println(igniter_ok ? "OK" : "OPEN — the test won't fire");
            if (cont_ok)
                Serial.println("[HOLD] PYRO1 shows continuity — this build never fires it, "
                               "but take the ejection charge out for a static fire.");
            hold_countdown_ms = 0;
#endif
            Serial.print("[ARM] SW401 CLOSED — new flight armed. " MAIN_PYRO_NAME " (main) Continuity: ");
            Serial.print(cont_ok ? "OK" : "OPEN");
            Serial.print("  pack=");
            Serial.print(pack_v, 2);
            Serial.println(" V");

            // Launch baseline: averaged over the next ALT_GROUND_SAMPLES
            // baro readings, fed in section 3 — never blocking, the
            // watchdog is live.
            alt_ground_capture_start(&alt_est);
            Serial.println("[ALT] Capturing launch ground reference — hold still...");
        } else if (on_pad && !arm_now && arm_prev) {
            fsm_set_armed(&fsm, false);
            alt_ground_capture_cancel(&alt_est);
            Serial.println("[ARM] SW401 OPEN — disarmed.");
            sd_save_pad = true;
        } else if (!arm_now && arm_prev && fsm.state == STATE_ABORT) {
            sd_save_pad = true;
        } else if (!arm_now && arm_prev && fsm.state >= STATE_POWERED && fsm.state <= STATE_MAIN) {
            Serial.println("[ARM] SW401 OPEN after launch — the log goes to the SD card once the rocket is down and still.");
        } else if (arm_now && !arm_prev && fsm.state >= STATE_POWERED && fsm.state <= STATE_MAIN &&
                   !fsm.resumed && on_ground) {
            // Nobody can close the switch in flight, so this is a false
            // liftoff on the ground. (A watchdog resume boots with it
            // already closed — that's the !fsm.resumed.)
            // Pyro power is now live with the FSM on its way to a deploy
            // (the apogee timeout alone gets there), so shut it all down.
            arm_refused = true;
            Serial.print("[ARM] SW401 CLOSED but the FSM is in ");
            Serial.print(STATE_NAMES[fsm.state]);
            Serial.println(" — NOT armed, pyros safed. No-go: open SW401 and power-cycle.");
            pyro_safe_all(&pyros);
            fsm_abort(&fsm);
        }
        // An edge while a launch trigger is being confirmed waits for the
        // answer: a bump then arms/disarms as normal, a liftoff is handled
        // above. Consuming it here would lose it.
        bool confirming = (fsm.state == STATE_IDLE || fsm.state == STATE_ARMED) &&
                          fsm.launch_detect_ms != 0;
        if (!confirming) arm_prev = arm_now;
        // Closed, but still inside the debounce: hold any fire until the
        // block above has ruled on it.
        arm_closing = arm_raw && !arm_now;
        // A false launch's deploy pulse, started with the switch open, must
        // not still be on as the switch closes.
        if (arm_closing && !pad_armed && pyros.main_firing) pyro_safe_all(&pyros);
    }

    // ── 1b. SD CARD HOT-SWAP ───────────────────────────────────
    // Without this the card was only mounted at boot: one pulled and put
    // back before arming was never re-initialised, so nothing reached it.
    // Removal is handled inside logger_card_poll(). Mounting blocks (up to
    // ~2 s for a bad card, longer to copy a waiting flight from flash), so
    // it only happens disarmed on the pad, with the watchdog widened
    // around it. A card inserted while armed waits until the switch opens.
    if (logger_card_poll() && fsm.state == STATE_IDLE && fsm.launch_detect_ms == 0) {
        watchdog_start(30000);
        logger_card_mount();
        watchdog_start(500);
        last_loop_time = micros();   // skip this tick: its dt would span the stall
        return;
    }

    // Serial commands
    if (Serial.available()) {
        char c = Serial.read();
        if (c == 'X') {
            fsm_abort(&fsm);
            pyro_safe_all(&pyros);
            Serial.println("[ARM] Abort via serial.");
        } else if (c == 'G') {
            if (fsm.state != STATE_IDLE) {
                Serial.println("[CAL] Gyro cal only allowed in IDLE.");
            } else {
                // Calibration blocks for 4+ s; the keepalive feeds the
                // 500 ms watchdog each sample so it doesn't reset mid-run.
                if (lsm6dsox_calibrate_gyro(&gyro_bias, [] { wdt.feed(); })) {
                    lsm6dsox_save_bias(&gyro_bias);
                    Serial.println("[CAL] Gyro bias saved to EEPROM.");
                }
            }
        } else if (c == 'R') {
            // Manual dump trigger — normally logger_finalize() runs
            // automatically on STATE_LANDED; this covers bench testing
            // or forcing a dump before landing is detected.
            logger_finalize();
        } else if (c == 'T') {
            telemetry_set_enabled(true);
            Serial.println("[TLM] Stream on.");
        } else if (c == 't') {
            telemetry_set_enabled(false);
            Serial.println("[TLM] Stream off.");
        } else if (c == 'U') {
            // USB CSV dump, independent of logger_finalize()'s idempotence.
            // The auto-finalize at STATE_LANDED fires the moment it's
            // reached, whether or not a USB cable is plugged in at that
            // exact instant — if it wasn't, that dump went nowhere. This
            // re-streams the RAM buffer on demand after recovery, any
            // number of times, as long as power hasn't been lost.
            logger_usb_dump();
        } else if (c == 'C') {
            logger_clock_command();   // C<unix time>: sets the clock that dates the SD files
        } else if (c == 'E') {
            fault_log_dump();
        } else if (c == 'e') {
            if (fsm.state == STATE_IDLE || fsm.state == STATE_ABORT) fault_log_clear();   // EEPROM write: ground only
        }
#ifdef SIM_MODE
        else {
            sim_command(c);   // scenario select, launch, reboot — see sim_hil.h
        }
#endif
    }

    // ── 2. SENSOR INGESTION ───────────────────────────────────
    LSM6DSOX_Data imu_data;
    lsm6dsox_read(&imu_data, &gyro_bias);
    track_gyro_bias(&imu_data, now_ms, dt);   // IMU axes, like the bias itself
    lsm6dsox_to_body(&imu_data);   // IMU axes -> body frame; everything below is body frame

    // Baro: gated by P_DA in lps22hb_read(); returns NaN when no new sample
    LPS22HB_Data baro_data;
    lps22hb_read(&baro_data);

    // Magnetometer: non-blocking, ~40 Hz. Holds the attitude filter's
    // heading (see mahrs_tick()), and goes to telemetry and the log.
    {
        mag_data m;
        if (mag_ok && mag_poll(&m)) {
            mag_apply_calib(&mag_cal, m.mag_x, m.mag_y, m.mag_z,
                            &mag_last.mag_x, &mag_last.mag_y, &mag_last.mag_z);
            mag_last_ms = now_ms;
        }
    }
    bool mag_fresh = mag_last_ms != 0 && now_ms - mag_last_ms < MAG_STALE_MS;

    // Body-frame copy for the filter; telemetry and the log keep chip axes.
    mag_data mag_body = mag_last;
    mag_body.valid = mag_fresh;
    mag_to_body(&mag_body);

    // ── 3. STATE ESTIMATION ───────────────────────────────────
    // Along the airframe — what the FSM's launch / burnout / upright checks
    // want, since thrust acts along it.
    float accel_up_g = -imu_data.ax;   // body +X toward tail; negate for "up"

    float accel_mag_g   = sqrtf(imu_data.ax*imu_data.ax +
                                 imu_data.ay*imu_data.ay +
                                 imu_data.az*imu_data.az);
    float gyro_rate_dps = sqrtf(imu_data.gx*imu_data.gx +
                                 imu_data.gy*imu_data.gy +
                                 imu_data.gz*imu_data.gz);

    mahrs_tick(&imu_data, &mag_body);

    // True vertical, from the attitude — what the altitude estimator wants.
    // Unlike accel_up_g it reads 1 g at rest whichever way the vehicle is
    // lying, so booting, laying it down or standing it up on the bench
    // doesn't kick the altitude (lying flat at boot used to dip it ~2.6 m
    // for ~10 s), and it takes only the vertical share of thrust in a tilt.
    float accel_vert_g = mahrs_vertical_accel_g(&imu_data);

    // T8: accel calibration samples — over the whole arming settle window
    // (see ARM_SETTLE_MS for why handling partway through doesn't spoil
    // it). Each arming edge starts from scratch; locked in when launch
    // detection arms, after fsm_update().
    {
        bool cal_window = fsm.state == STATE_ARMED && !fsm.launch_armed;
        if (cal_window && !cal_window_prev) alt_calibrate_reset(&alt_est);
        if (cal_window) alt_calibrate_sample(&alt_est, accel_vert_g);   // same signal alt_update() integrates
        cal_window_prev = cal_window;
    }

    float pressure_for_est = baro_data.valid ? (baro_data.pressure_pa / 100.0f) : NAN;

    // Launch ground reference capture, started on the SW401 arming edge.
    // Runs before alt_update() so the tick that completes it already
    // measures against the new reference. If launch detection starts
    // first, abandon it — an average spanning liftoff would be wrong.
    if (alt_est.ground_capturing) {
        bool on_pad = (fsm.state == STATE_IDLE || fsm.state == STATE_ARMED) &&
                      fsm.launch_detect_ms == 0;
        if (!on_pad) {
            alt_ground_capture_cancel(&alt_est);
            Serial.println("[ALT] Launch began before ground reference finished — keeping previous baseline.");
        } else {
            switch (alt_ground_capture_sample(&alt_est, pressure_for_est)) {
                case ALT_CAPTURE_DONE:
                    Serial.print("[ALT] Launch ground reference set: ");
                    Serial.print(alt_est.ground_pressure, 3);
                    Serial.print(" hPa (");
                    Serial.print(alt_est.ground_cap_used);
                    Serial.print(" of ");
                    Serial.print(ALT_GROUND_SAMPLES);
                    Serial.println(" samples, outliers dropped). Altitude zeroed.");
                    fsm_reset_climb_ref(&fsm);   // the re-zero steps the baro altitude
                    break;
                case ALT_CAPTURE_RESTARTED:
                    Serial.print("[ALT] Ground reference rejected — only ");
                    Serial.print(alt_est.ground_cap_used);
                    Serial.print(" of ");
                    Serial.print(ALT_GROUND_SAMPLES);
                    Serial.println(" samples near the median. Recapturing — hold still...");
                    break;
                case ALT_CAPTURE_PENDING:
                    break;
            }
        }
    }

    // T8: update altitude estimator every tick (NaN pressure = accel-only update)
    alt_update(&alt_est, pressure_for_est, accel_vert_g, dt);

    RocketAttitude attitude;
    mahrs_get_attitude(&attitude);

    float q0, q1, q2, q3;
    mahrs_get_quaternion(&q0, &q1, &q2, &q3);

    // ── 4. FLIGHT STATE MACHINE ───────────────────────────────
    fsm_update(&fsm, accel_up_g, alt_est.velocity_ms,
               accel_mag_g, gyro_rate_dps, alt_est.altitude_m,
               alt_est.baro_altitude_m, imu_data.valid);

    // Accel bias lock, at the end of the arming settle window.
    if (fsm.launch_armed && !launch_armed_prev) {
        ready_beep_ms = now_ms ? now_ms : 1;   // long beep: launch detection live
#ifdef HOLD_DOWN_TEST
        hold_countdown_ms = now_ms ? now_ms : 1;
        hold_last_call_s  = 0;
        Serial.print("[HOLD] COUNTDOWN — igniter fires in ");
        Serial.print(HOLD_COUNTDOWN_MS / 1000);
        Serial.println(" s. Send X or open SW401 to abort.");
#endif
        if (alt_calibrate_finish(&alt_est)) {   // T8: lock in accel bias before flight
            Serial.print("[INIT] Accel bias locked in: ");
            Serial.print(alt_est.accel_bias_ms2, 3);
            Serial.println(" m/s^2. Velocity zeroed, altitude re-synced to baro.");
        } else {
            Serial.println("[INIT] Accel calibration rejected; bias will be learned from the baro.");
        }
    }
    launch_armed_prev = fsm.launch_armed;

#ifdef HOLD_DOWN_TEST
    // Hold-down countdown → ignition → burn window.
    if (hold_countdown_ms != 0) {
        if (fsm.state != STATE_ARMED || !arm_now) {
            hold_countdown_ms = 0;
            Serial.println("[HOLD] Countdown aborted.");
        } else {
            uint32_t left_ms = HOLD_COUNTDOWN_MS - min(now_ms - hold_countdown_ms, (uint32_t)HOLD_COUNTDOWN_MS);
            uint32_t left_s  = (left_ms + 999) / 1000;
            if (left_s != hold_last_call_s && (left_s <= 10 || left_s % 5 == 0) && left_s > 0) {
                hold_last_call_s = left_s;
                Serial.print("[HOLD] T-");
                Serial.println(left_s);
            }
            if (left_ms == 0) {
                hold_countdown_ms = 0;
                if (!igniter_ok) {
                    Serial.println("[HOLD] Igniter continuity was OPEN — NOT firing. Open SW401 and check it.");
                    fsm_abort(&fsm);
                } else {
                    Serial.println("[HOLD] IGNITION — firing PYRO2.");
                    pyro_fire_drogue(&pyros);   // PYRO2 = igniter in this build
                    fsm_hold_down_ignite(&fsm);
                }
            }
        }
    }
    if (fsm.state == STATE_POWERED && now_ms - fsm.powered_entry_ms >= HOLD_BURN_WINDOW_MS)
        fsm_hold_down_end(&fsm);
#endif

    bool state_changed = fsm_state_changed(&fsm);

    // Refresh the flight record so a watchdog reset can pick up from here.
    if (state_changed || now_ms - resume_saved_ms >= RESUME_SAVE_INTERVAL_MS) {
        resume_saved_ms = now_ms;
        ResumeRecord r;
        r.state           = fsm.state;
        r.flight_proven   = fsm.peak_velocity_ms > MIN_FLIGHT_VELOCITY_MS;
        r.ms_since_launch = fsm.powered_entry_ms ? now_ms - fsm.powered_entry_ms : 0;
        r.ground_hpa      = alt_est.ground_pressure;
        r.peak_altitude_m = fsm.peak_altitude_m;
        resume_save(&r);
    }

    // Faults. A liftoff called with SW401 open is only noted: it may be a
    // real unarmed launch. Closing the switch on it (arm_refused) proves it
    // false, and that's when it is saved.
    if (state_changed) {
        if (fsm.state == STATE_POWERED && !pad_armed) {
            fault_capture(FAULT_FALSE_LAUNCH, &imu_data, now_ms);
        } else if (fsm.state == STATE_ABORT && !fault_active) {
            if (arm_refused) {
                if (fault_now.cause != FAULT_FALSE_LAUNCH) fault_capture(FAULT_FALSE_LAUNCH, &imu_data, now_ms);
                fault_active = true;
            } else if (fsm.imu_fault) {
                fault_capture(FAULT_IMU_PAD, &imu_data, now_ms);
                fault_active = true;
            }
            if (fault_active) {
                pyro_safe_all(&pyros);   // before the EEPROM write, which can stall
                fault_log_save(&fault_now);
                digitalWriteFast(PIN_LED_RED, HIGH);
                Serial.println("[FAULT] NOT FLYABLE - saved:");
                fault_log_print(&fault_now);
                fault_said_ms = now_ms;
            }
        }
    }
    fault_report(now_ms);

    if (state_changed) {
        mahrs_set_phase(fsm.state);
        logger_checkpoint(fsm.state, alt_est.altitude_m);

        switch (fsm.state) {
            // No PID reset here — that now happens on fsm.tvc_enabled's
            // rising edge in section 5 below, which fires at the initial
            // launch-accel trigger (i.e. before STATE_POWERED is even
            // entered — see item 3 in the firmware review).
            case STATE_MAIN:
                // First attempt on entry; section 6 retries every loop
                // until it actually fires (pyro_fire_main() can decline —
                // e.g. not armed — and this is a one-shot switch block).
#ifndef HOLD_DOWN_TEST
                if (!arm_closing) pyro_fire_main(&pyros, alt_est.altitude_m);
#endif
                break;
            case STATE_LANDED:
                servo_disable();
                logger_finalize();
                Serial.println("[INFO] Landed. Flight log written to SD.");
                break;
            case STATE_ABORT:
                pyro_safe_all(&pyros);
                servo_center();
                break;
            default:
                break;
        }
    }

    // SW401 opened: copy the flash log to the SD card. On the pad (or
    // aborted) right away; after a launch only once the rocket is down —
    // then it closes the flight out like a detected landing would.
    if (sd_save_pad) {
        sd_save_pad = false;
        logger_save_to_sd();
    }
    if (!arm_now && !sd_flight_done && fsm.state >= STATE_POWERED && fsm.state <= STATE_MAIN &&
        now_ms - fsm.powered_entry_ms >= SW401_SAVE_MIN_FLIGHT_MS) {
        bool still = imu_data.valid &&
                     accel_mag_g > LANDED_ACCEL_LOW_G && accel_mag_g < LANDED_ACCEL_HIGH_G &&
                     gyro_rate_dps < LANDED_GYRO_THRESHOLD_DPS;
        if (!still)                sd_still_ms = 0;
        else if (sd_still_ms == 0) sd_still_ms = now_ms ? now_ms : 1;
        else if (now_ms - sd_still_ms >= SW401_SAVE_STILL_MS) {
            sd_still_ms    = 0;
            sd_flight_done = true;
            Serial.println("[LOGGER] SW401 open and the rocket is down — closing out the flight log.");
            logger_finalize();   // once only; the landing detector's later call is a no-op
        }
    } else {
        sd_still_ms = 0;
    }

    // ── 5. CONTROL & ACTUATION ────────────────────────────────
    // Gated on fsm.tvc_enabled, not on fsm.state == STATE_POWERED — the
    // FSM now sets tvc_enabled true at the initial launch-accel trigger,
    // before liftoff is even confirmed, so the airframe is steered through
    // the slowest / least aerodynamically damped part of the flight too
    // (see item 3 in the firmware review). A rising edge on tvc_enabled
    // resets both PID controllers so a stale integral from a prior false
    // trigger never carries into a real one.
    float pitch_cmd = 0.0f;
    float yaw_cmd   = 0.0f;

    if (fsm.tvc_enabled && !tvc_enabled_prev) {
        pid_reset(&pid_pitch);
        pid_reset(&pid_yaw);
    }
    tvc_enabled_prev = fsm.tvc_enabled;

    if (fsm.tvc_enabled) {
        pitch_cmd = pid_update(&pid_pitch, 0.0f, attitude.tip_a, dt);
        yaw_cmd   = pid_update(&pid_yaw,   0.0f, attitude.tip_b, dt);
        servo_set_pitch(pitch_cmd);
        servo_set_yaw(yaw_cmd);
    } else {
        servo_center();
    }

    // ── 6. HOUSEKEEPING ───────────────────────────────────────
    // Retry the main charge every loop until it actually fires — it's
    // only called once on state entry above, and pyro_fire_main() can
    // legitimately decline once (e.g. transient not-armed) with nothing
    // else that would ever ask again.
#ifndef HOLD_DOWN_TEST   // the hold-down build never fires the ejection charge
    if (fsm.state == STATE_MAIN && !pyros.main_fired && !arm_closing) {
        pyro_fire_main(&pyros, alt_est.altitude_m);
    }
#endif
    pyro_update(&pyros);
    indicator_update(&indicator, fsm.state);

    // Buzzer follows ARM_SENSE and nothing else: high (SW401 closed, pyro
    // battery connected) → armed pattern, in every state, including a
    // switch already closed at boot; low → silent. After landing the armed
    // pattern becomes the locator. buzzer_set() is idempotent, so calling
    // it every tick doesn't restart the pattern. The exceptions: the long
    // beep that marks the end of the 30 s arming settle, cut short if the
    // switch opens or the state leaves ARMED; and the fault pattern when
    // the board can't fly — ABORT, or an arming it refused (arm_refused).
    // With USB plugged in, the fault pattern plays with the switch open too.
    {
        if (ready_beep_ms != 0 &&
            (!arm_now || fsm.state != STATE_ARMED || now_ms - ready_beep_ms >= BUZZ_LAUNCH_READY_MS))
            ready_beep_ms = 0;

        buzzer_pattern_t want = BUZZ_SILENT;
        if (arm_now) {
            if (fsm.state == STATE_LANDED) want = BUZZ_LOCATOR;
            else if (fsm.state == STATE_ABORT || arm_refused) want = BUZZ_FAULT;
            else if (ready_beep_ms != 0)   want = BUZZ_LAUNCH_READY;
#ifdef HOLD_DOWN_TEST
            else if (hold_countdown_ms != 0)
                want = (now_ms - hold_countdown_ms >= HOLD_COUNTDOWN_MS - HOLD_COUNTDOWN_FAST_MS)
                       ? BUZZ_COUNTDOWN : BUZZ_LOCATOR;
#endif
            else                           want = cont_open ? BUZZ_CONT_OPEN : BUZZ_ARMED;
        }
        else if (fault_active && usb_configuration) want = BUZZ_FAULT;   // on the bench, switch open too
        buzzer_set(&buzz, want);
    }
    buzzer_update(&buzz);
    heartbeat_update(now_ms);

#ifdef SIM_MODE
    sim_observe(&fsm, pyros.main_fired, alt_est.altitude_m);   // deploys the simulated chute, grades the run
#endif

    // ── 6b. BENCH TELEMETRY ───────────────────────────────────
    // One $TLM frame every TLM_DIVIDER ticks while the stream is on.
    // Sits before section 7's STATE_LANDED early return so the
    // dashboard keeps updating after touchdown. telemetry_emit() drops
    // a frame rather than block when the USB buffer is full.
    if (baro_data.valid) {
        baro_last_ms  = now_ms;
        baro_last_hpa = baro_data.pressure_pa / 100.0f;
        baro_last_c   = baro_data.temperature_c;
    }

    if (++tlm_tick >= TLM_DIVIDER) {
        tlm_tick = 0;
        if (telemetry_enabled()) {
            TelemetryFrame t;
            t.t_ms  = now_ms;
            t.state = (uint8_t)fsm.state;

            uint8_t flags = 0;
            if (imu_data.valid)                     flags |= TLM_F_IMU_VALID;
            if (baro_last_ms != 0 &&
                now_ms - baro_last_ms < TLM_BARO_STALE_MS) flags |= TLM_F_BARO_OK;
            if (fsm.tvc_enabled)                    flags |= TLM_F_TVC_LIVE;
            if (arm_now)                            flags |= TLM_F_ARM_SWITCH;
            if (fsm.launch_armed)                   flags |= TLM_F_LAUNCH_ARMED;
            if (fsm.launch_detect_ms != 0)          flags |= TLM_F_LAUNCH_DET;
            if (alt_est.ground_capturing)           flags |= TLM_F_GROUND_CAP;
            if (pyros.main_fired)                   flags |= TLM_F_MAIN_FIRED;
            t.flags = flags;

            t.q0 = q0; t.q1 = q1; t.q2 = q2; t.q3 = q3;
            t.tip_a = attitude.tip_a;
            t.tip_b = attitude.tip_b;
            t.spin  = attitude.spin;

            t.gx = imu_data.gx; t.gy = imu_data.gy; t.gz = imu_data.gz;
            t.ax = imu_data.ax; t.ay = imu_data.ay; t.az = imu_data.az;
            t.mx = mag_fresh ? mag_last.mag_x : NAN;
            t.my = mag_fresh ? mag_last.mag_y : NAN;
            t.mz = mag_fresh ? mag_last.mag_z : NAN;

            t.alt_m      = alt_est.altitude_m;
            t.vel_ms     = alt_est.velocity_ms;
            t.baro_alt_m = alt_est.baro_altitude_m;
            t.press_hpa  = baro_last_hpa;
            t.temp_c     = baro_last_c;

            t.pid_p      = pitch_cmd;
            t.pid_y      = yaw_cmd;
            t.servo_p_us = servo_get_pitch_us();
            t.servo_y_us = servo_get_yaw_us();

            t.pack_v  = read_pack_voltage();
            t.loop_us = micros() - now_us;

            telemetry_emit(&t);
        }
    }

    // ── 7. LOGGING ────────────────────────────────────────────
    // Stop once landed. logger_write() runs unconditionally otherwise, so
    // the ring buffer would keep recording nothing but ground noise after
    // touchdown — with no SD card, that overwrites the actual flight data
    // within LOG_RAM_CAPACITY/125Hz (~32 s) if nobody's retrieved it yet.
    // STATE_ABORT keeps logging — that's when you want the most data, not
    // the least, and it doesn't wrap into STATE_LANDED on its own.
    if (fsm.state == STATE_LANDED) return;

    LogRecord rec;

    rec.timestamp_ms = now_ms;

    rec.roll  = attitude.tip_b;
    rec.pitch = attitude.tip_a;
    rec.yaw   = attitude.spin;
    rec.q0    = q0; rec.q1 = q1; rec.q2 = q2; rec.q3 = q3;

    rec.gx = imu_data.gx; rec.gy = imu_data.gy; rec.gz = imu_data.gz;
    rec.ax = imu_data.ax; rec.ay = imu_data.ay; rec.az = imu_data.az;

    rec.mx = mag_fresh ? mag_last.mag_x : NAN;   // magnetometer's own axes, calibrated
    rec.my = mag_fresh ? mag_last.mag_y : NAN;
    rec.mz = mag_fresh ? mag_last.mag_z : NAN;

    rec.temperature_c = baro_data.valid ? baro_data.temperature_c : NAN;
    rec.pressure_hpa  = baro_data.valid ? (baro_data.pressure_pa / 100.0f) : NAN;
    rec.altitude_m    = alt_est.altitude_m;      // T8: real altitude
    rec.velocity_ms   = alt_est.velocity_ms;     // T8: estimator velocity

    rec.servo_pitch_us = servo_get_pitch_us();
    rec.servo_yaw_us   = servo_get_yaw_us();
    rec.pid_pitch_out  = pitch_cmd;
    rec.pid_yaw_out    = yaw_cmd;

    rec.flight_state = (uint8_t)fsm.state;
    rec.imu_valid    = imu_data.valid;
    rec.baro_valid   = baro_data.valid;   // T9: set correctly now that T7 is landed
    rec.mag_valid    = mag_fresh;

    // The flash log may only start over when full if this is a quiet pad
    // wait — once any launch trigger has been seen, everything is kept.
    logger_allow_wrap(fsm.state == STATE_ARMED && !fsm.launch_seen);
    logger_write(&rec);
}
